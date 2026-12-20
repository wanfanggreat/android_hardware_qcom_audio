/*
 * Copyright (c) 2026, The TB-J716F Project. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *     * Redistributions of source code must retain the above copyright
 *     * Redistributions in binary form must reproduce the above copyright
 *     * Neither the name of The Linux Foundation nor the names of its
 *       contributors may be used to endorse or promote products derived
 *       from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
 * TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
 * PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER
 * OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * R4.7 P3 HAL selection shim (audio.primary.p11_pro_plus, 32-bit only).
 *
 * Installed by the device tree (P1) as
 * /vendor/lib/hw/audio.primary.p11_pro_plus.so and selected by libhardware
 * when ro.hardware.audio.primary=p11_pro_plus (see REPORT.md for the
 * hardware/libhardware/hardware.c citations).  This shim does not
 * implement audio itself: shim_open() reads persist.vendor.audio.hal
 * ("stock" / "caf", unset = caf) and delegates to the real HAL module:
 *
 *   caf   (default): /vendor/lib/hw/audio.primary.kona.so
 *   stock:           /vendor/lib/hw/audio.primary.lenovo-stock.so
 *                    (stock ZUI blob, SONAME fixed by P1 to match)
 *
 * Failure handling: any load failure (dlopen / dlsym("HMI") / id check /
 * missing open method) of the requested module, and any open() failure
 * of a requested stock module, log loudly and retry once with the CAF
 * module.  Only if CAF also fails is an error returned, so a broken
 * stock blob can never crash-loop the audio service the way a plain
 * ro.hardware.audio.primary selection would (libhardware does not fall
 * through to another variant after a load failure).
 *
 * Close handling needs no forwarding: the real module's open() fills in
 * device->common.close / common.module (CAF adev_open:
 * common.module = the module pointer passed in, common.close =
 * adev_close).  audio_hw_device_close() (hardware/audio.h) calls
 * device->common.close directly and the HIDL wrapper's destructor goes
 * through that path, so close always lands in the real module.  This
 * shim never dlcloses anything either (the HIDL audio service never
 * dlcloses its HAL; see REPORT.md residual-risk note), so the real
 * HMI/dso stays valid for the process lifetime.  To keep that
 * invariant true for any other consumer, try_load() sets
 * real_hmi->dso = handle exactly like libhardware's load() does for
 * the shim itself.
 *
 * The selected module is resolved once and cached for the process
 * lifetime (guarded by g_lock): changing persist.vendor.audio.hal
 * takes effect on the next audioserver restart / reboot, exactly like
 * the ro.hardware.* selection it sits behind.  A hot swap mid-process
 * would be unsafe anyway because the real HAL caches a singleton
 * device instance behind a refcount.
 */

#define LOG_TAG "AudioHalShim"

#include <cstdio>
#include <dlfcn.h>
#include <errno.h>
#include <pthread.h>
#include <string.h>

#include <log/log.h>
#include <cutils/properties.h>
#include <hardware/hardware.h>
#include <hardware/audio.h>

namespace {

const char kCafPath[] = "/vendor/lib/hw/audio.primary.kona.so";
const char kStockPath[] = "/vendor/lib/hw/audio.primary.lenovo-stock.so";
const char kHalProp[] = "persist.vendor.audio.hal";

pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
void* g_handle = nullptr;        /* kept loaded for process lifetime */
hw_module_t* g_hmi = nullptr;    /* real module (HMI) of cached path */
char g_path[128] = {0};          /* cached_path string, "" if none */
bool g_valid = false;

int shim_open(const struct hw_module_t* module, const char* id,
              struct hw_device_t** device);

/* Load one real HAL module by absolute path.  On success *handle_out /
 * *hmi_out are set and hmi->dso mirrors libhardware load() behaviour.
 * On failure the dlopened handle is deliberately leaked (never
 * dlclosed): the library's constructors have already run, and the
 * process-lifetime leak is both simpler and safer here.  Returns true
 * on success. */
bool try_load(const char* path, void** handle_out, hw_module_t** hmi_out) {
    void* handle = dlopen(path, RTLD_NOW);
    if (handle == nullptr) {
        const char* err = dlerror();
        ALOGE("%s: dlopen(%s) failed: %s", __func__, path,
              err != nullptr ? err : "unknown");
        return false;
    }

    void* sym = dlsym(handle, HAL_MODULE_INFO_SYM_AS_STR);
    if (sym == nullptr) {
        const char* err = dlerror();
        ALOGE("%s: dlsym(%s) in %s failed: %s", __func__,
              HAL_MODULE_INFO_SYM_AS_STR, path,
              err != nullptr ? err : "unknown");
        return false;
    }

    hw_module_t* hmi = reinterpret_cast<hw_module_t*>(sym);
    if (hmi->id == nullptr ||
        strcmp(hmi->id, AUDIO_HARDWARE_MODULE_ID) != 0) {
        ALOGE("%s: %s: HMI id mismatch (got \"%s\", want \"%s\")",
              __func__, path, hmi->id != nullptr ? hmi->id : "(null)",
              AUDIO_HARDWARE_MODULE_ID);
        return false;
    }
    if (hmi->methods == nullptr || hmi->methods->open == nullptr) {
        ALOGE("%s: %s: HMI has no methods.open", __func__, path);
        return false;
    }

    /* Mirror libhardware load(): publish the handle on the module so
     * device->common.module->dso (set by the real open from the module
     * pointer we pass it) is valid. */
    hmi->dso = handle;
    *handle_out = handle;
    *hmi_out = hmi;
    return true;
}

/* Resolve and cache the real module.  Caller must hold g_lock.
 * want_stock selects the first path; on load failure of a requested
 * stock module, retries once with CAF (loud log).  Returns true when
 * g_hmi/g_path describe a loaded module. */
bool resolve_locked(bool want_stock) {
    void* handle = nullptr;
    hw_module_t* hmi = nullptr;
    const char* first = want_stock ? kStockPath : kCafPath;

    if (g_valid)
        return true;

    if (!try_load(first, &handle, &hmi)) {
        if (!want_stock)
            return false;
        ALOGE("%s: requested stock HAL (%s) failed to load; "
              "falling back to CAF HAL (%s)", __func__, kStockPath,
              kCafPath);
        if (!try_load(kCafPath, &handle, &hmi))
            return false;
        first = kCafPath;
    }

    g_handle = handle;
    g_hmi = hmi;
    snprintf(g_path, sizeof(g_path), "%s", first);
    g_valid = true;
    ALOGI("%s: selected real HAL module: %s (hmi id=\"%s\" name=\"%s\")",
          __func__, g_path, hmi->id,
          hmi->name != nullptr ? hmi->name : "(null)");
    return true;
}

int shim_open(const struct hw_module_t* module, const char* id,
              struct hw_device_t** device) {
    (void)module; /* the shim's own HMI is never forwarded */
    char prop[PROPERTY_VALUE_MAX] = {0};
    char path_used[128] = {0};
    hw_module_t* hmi = nullptr;
    const char* real_id;
    bool want_stock;
    int rc;

    if (device == nullptr)
        return -EINVAL;
    *device = nullptr;

    /* Pass the instance id through unchanged; audio_hw_device_open
     * passes AUDIO_HARDWARE_INTERFACE ("audio_hw_if") and the real
     * module validates it (CAF adev_open strcmp()s against that
     * macro).  Any other id (incl. "primary" from other callers) is
     * likewise forwarded untouched.  Guard NULL so a strcmp inside
     * the real module can never dereference NULL through us. */
    real_id = id != nullptr ? id : AUDIO_HARDWARE_INTERFACE;

    property_get(kHalProp, prop, "");
    if (prop[0] == '\0' || strcmp(prop, "caf") == 0) {
        want_stock = false;
    } else if (strcmp(prop, "stock") == 0) {
        want_stock = true;
    } else {
        ALOGW("%s: %s=\"%s\" is neither \"caf\" nor \"stock\"; "
              "using CAF HAL", __func__, kHalProp, prop);
        want_stock = false;
    }

    pthread_mutex_lock(&g_lock);
    if (!resolve_locked(want_stock)) {
        pthread_mutex_unlock(&g_lock);
        ALOGE("%s: could not load any real audio HAL "
              "(requested %s)", __func__,
              want_stock ? "stock" : "caf");
        return -EIO;
    }
    hmi = g_hmi;
    snprintf(path_used, sizeof(path_used), "%s", g_path);
    pthread_mutex_unlock(&g_lock);

    /* Real open runs outside g_lock: CAF adev_open takes its own
     * init lock and refcounts a singleton instance, and holding our
     * lock across it would only add deadlock surface.  Passing the
     * REAL hmi (not the shim's) is essential: the real open stores
     * it in device->common.module and installs its own close. */
    rc = hmi->methods->open(hmi, real_id, device);

    if (rc != 0 && want_stock && strcmp(path_used, kStockPath) == 0) {
        ALOGE("%s: stock HAL open(\"%s\") failed rc=%d; retrying "
              "with CAF HAL (%s)", __func__, real_id, rc, kCafPath);
        *device = nullptr;
        pthread_mutex_lock(&g_lock);
        if (g_valid && strcmp(g_path, kStockPath) == 0) {
            /* Forget the stock module as the cached selection.
             * g_handle intentionally NOT dlclosed (see try_load). */
            g_valid = false;
            g_hmi = nullptr;
            g_path[0] = '\0';
        }
        if (resolve_locked(false)) {
            hmi = g_hmi;
            snprintf(path_used, sizeof(path_used), "%s", g_path);
        } else {
            hmi = nullptr;
        }
        pthread_mutex_unlock(&g_lock);
        if (hmi != nullptr)
            rc = hmi->methods->open(hmi, real_id, device);
    }

    if (rc == 0) {
        ALOGI("%s: opened id=\"%s\" via %s (prop %s=\"%s\")",
              __func__, real_id, path_used, kHalProp,
              prop[0] != '\0' ? prop : "(unset)");
    } else {
        ALOGE("%s: open(id=\"%s\") failed rc=%d via %s "
              "(prop %s=\"%s\")", __func__, real_id, rc, path_used,
              kHalProp, prop[0] != '\0' ? prop : "(unset)");
    }
    return rc;
}

struct hw_module_methods_t shim_methods = { shim_open };

}  // namespace

extern "C" {

/* Positional aggregate init matching struct hw_module_t layout
 * (tag, module_api_version, hal_api_version, id, name, author,
 * methods, dso, reserved[]).  The trailing {} value-initializes
 * reserved[] so -Wmissing-field-initializers stays silent. */
struct hw_module_t HMI = {
    HARDWARE_MODULE_TAG,
    AUDIO_MODULE_API_VERSION_0_1,
    HARDWARE_HAL_API_VERSION,
    AUDIO_HARDWARE_MODULE_ID,
    "primary",
    "TB-J716F R4.7 HAL selection shim (caf/stock)",
    &shim_methods,
    nullptr,
    {},
};

}  // extern "C"
