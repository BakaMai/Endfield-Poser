#pragma once
#include "core/base.h"
#include "core/il2cpp_api.h"
#include "core/game_hooks.h"
#include <windows.h>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>

// Lightweight runtime diagnostic & emergency reset helper for post-MMD camera
// mouse sensitivity drift. Pass-through hooks CameraManager::OnInput(float, float)
// without modifying input, and captures all camera/input sensitivity factors on
// MMD camera capture, restore, and manual user snapshots.
namespace camera_diag {

static bool initialized = false;
static bool onInputHooked = false;
static void *levelCtrlClass = nullptr;
static void *m_getCurController = nullptr;
static void *m_getInputType = nullptr;
static void *m_getCachedSpeedX = nullptr;
static void *m_getCachedSpeedY = nullptr;
static void *m_getCurrentConfig = nullptr;
static void *m_getParam = nullptr;
static void *m_onReset = nullptr;
static void *m_getXDragSpeed = nullptr;
static void *m_getYDragSpeed = nullptr;
static void *m_paramGetConfig = nullptr;
static void *m_paramGetCurrZoom = nullptr;
static void *m_cfgGetHSpeed = nullptr;
static void *m_cfgGetVSpeed = nullptr;
static void *m_getTimeScale = nullptr;
static void *m_setTimeScale = nullptr;
static void *m_camGetFov = nullptr;
static void *m_camGetOrtho = nullptr;
static void *m_camGetPhys = nullptr;

using OnInputFn = void(__fastcall *)(void *self, float dx, float dy, void *method);
static OnInputFn origOnInput = nullptr;

static std::atomic<uint64_t> totalCalls{0};
static std::atomic<uint32_t> curFrameCalls{0};
static std::atomic<uint32_t> maxCallsPerFrame{0};
static std::atomic<float> lastDx{0.f}, lastDy{0.f};
static std::atomic<float> peakAbsDx{0.f}, peakAbsDy{0.f};
static std::atomic<bool> snapshotRequested{false};
static std::atomic<bool> resetRequested{false};
static std::mutex summaryMutex;
static char lastSummary[512] = "尚无快照";

static bool SigCheck(void *method, bool isStatic, int retType, int pCount,
                     int p0 = -1, int p1 = -1) {
  if (!method || !il2cpp_method_get_flags || !il2cpp_method_get_param_count ||
      !il2cpp_method_get_return_type || !il2cpp_type_get_type || !il2cpp_method_get_param)
    return false;
  uint32_t flags = 0;
  if (bool(il2cpp_method_get_flags(method, &flags) & 0x10) != isStatic) return false;
  if (il2cpp_method_get_param_count(method) != (uint32_t)pCount) return false;
  if (retType >= 0 && il2cpp_type_get_type(il2cpp_method_get_return_type(method)) != retType)
    return false;
  if (p0 >= 0 && il2cpp_type_get_type(il2cpp_method_get_param(method, 0)) != p0) return false;
  if (p1 >= 0 && il2cpp_type_get_type(il2cpp_method_get_param(method, 1)) != p1) return false;
  return true;
}

static void *FindMethod(void *klass, const char *name, bool isStatic, int retType,
                        int pCount = 0, int p0 = -1, int p1 = -1) {
  if (!klass || !il2cpp_class_get_methods || !il2cpp_method_get_name) return nullptr;
  void *iter = nullptr;
  while (void *m = il2cpp_class_get_methods(klass, &iter)) {
    const char *mn = il2cpp_method_get_name(m);
    if (mn && strcmp(mn, name) == 0 && SigCheck(m, isStatic, retType, pCount, p0, p1))
      return m;
  }
  return nullptr;
}

static bool InvokeRaw(void *method, void *obj, void **args, void **outBox) {
  if (!method || !il2cpp_runtime_invoke) return false;
  __try {
    void *exc = nullptr;
    void *res = il2cpp_runtime_invoke(method, obj, args, &exc);
    if (outBox) *outBox = res;
    return !exc;
  } __except (1) {
    return false;
  }
}

template <class T>
static bool ReadVal(void *method, void *obj, T &out) {
  void *box = nullptr;
  if (!InvokeRaw(method, obj, nullptr, &box) || !box) return false;
  __try {
    memcpy(&out, static_cast<char *>(box) + 16, sizeof(T));
    return true;
  } __except (1) {
    return false;
  }
}

static void *ReadObj(void *method, void *obj) {
  void *res = nullptr;
  if (!InvokeRaw(method, obj, nullptr, &res)) return nullptr;
  return res;
}

static void *ClassOf(void *obj) {
  if (!obj || !il2cpp_object_get_class) return nullptr;
  __try {
    return il2cpp_object_get_class(obj);
  } __except (1) {
    return nullptr;
  }
}

static const char *ClassNameOf(void *obj) {
  void *cls = ClassOf(obj);
  if (!cls || !il2cpp_class_get_name) return obj ? "?" : "null";
  __try {
    const char *nm = il2cpp_class_get_name(cls);
    return nm ? nm : "?";
  } __except (1) {
    return "!";
  }
}

static void UpdateMaxFloat(std::atomic<float> &target, float value) {
  float cur = target.load(std::memory_order_relaxed);
  while (value > cur && !target.compare_exchange_weak(cur, value, std::memory_order_relaxed)) {}
}

static void __fastcall OnInputHook(void *self, float dx, float dy, void *method) {
  totalCalls.fetch_add(1, std::memory_order_relaxed);
  uint32_t c = curFrameCalls.fetch_add(1, std::memory_order_relaxed) + 1;
  uint32_t m = maxCallsPerFrame.load(std::memory_order_relaxed);
  while (c > m && !maxCallsPerFrame.compare_exchange_weak(m, c, std::memory_order_relaxed)) {}
  lastDx.store(dx, std::memory_order_relaxed);
  lastDy.store(dy, std::memory_order_relaxed);
  const float adx = fabsf(dx), ady = fabsf(dy);
  UpdateMaxFloat(peakAbsDx, adx);
  UpdateMaxFloat(peakAbsDy, ady);
  static ULONGLONG s_lastMultiLog = 0;
  static ULONGLONG s_lastSpikeLog = 0;
  if (c > 1) {
    ULONGLONG now = GetTickCount64();
    if (now - s_lastMultiLog >= 1000) {
      s_lastMultiLog = now;
      Log("[CAM-DIAG] WARN duplicate CameraManager.OnInput in same frame: calls=%u dx=%.4f dy=%.4f", c, dx, dy);
    }
  }
  if (adx > 4.0f || ady > 4.0f) {
    ULONGLONG now = GetTickCount64();
    if (now - s_lastSpikeLog >= 1000) {
      s_lastSpikeLog = now;
      Log("[CAM-DIAG] WARN large CameraManager.OnInput delta: dx=%.4f dy=%.4f calls=%u", dx, dy, c);
    }
  }
  if (origOnInput) origOnInput(self, dx, dy, method);
}

static void Initialize(void **assemblies, size_t count) {
  if (initialized) return;
  initialized = true;
  auto camMgr = FindClass("Beyond.Gameplay.View", "CameraManager", assemblies, count);
  levelCtrlClass = FindClass("Beyond.Gameplay.View", "LevelCameraController", assemblies, count);
  auto inputCfg = FindClass("", "CameraInputCtrlConfig", assemblies, count);
  auto paramCls = FindClass("Beyond.Gameplay.View", "CameraControlParam", assemblies, count);
  auto cfgRtCls = FindClass("Beyond.Gameplay.View", "CameraControlConfigRuntime", assemblies, count);
  auto devInfo = FindClass("Beyond", "DeviceInfo", assemblies, count);
  auto setting = FindClass("Beyond", "GameSetting", assemblies, count);
  auto timeCls = FindClass("UnityEngine", "Time", assemblies, count);
  auto camCls = FindClass("UnityEngine", "Camera", assemblies, count);

  void *m_onInput = FindMethod(camMgr, "OnInput", false, 0x01, 2, 0x0c, 0x0c);
  m_getCurController = FindMethod(camMgr, "get_curController", false, 0x12, 0);
  m_getCurrentConfig = FindMethod(levelCtrlClass, "get_currentConfig", false, 0x12, 0);
  m_getParam = FindMethod(levelCtrlClass, "get_param", false, 0x12, 0);
  m_onReset = FindMethod(levelCtrlClass, "OnReset", false, 0x01, 0);
  m_getXDragSpeed = FindMethod(inputCfg, "get_xDragSpeed", false, 0x0c, 0);
  m_getYDragSpeed = FindMethod(inputCfg, "get_yDragSpeed", false, 0x0c, 0);
  m_paramGetConfig = FindMethod(paramCls, "get_config", false, 0x12, 0);
  m_paramGetCurrZoom = FindMethod(paramCls, "get_currZoomScale", false, 0x0c, 0);
  m_cfgGetHSpeed = FindMethod(cfgRtCls, "get_horizontalSpeedFactor", false, 0x0c, 0);
  m_cfgGetVSpeed = FindMethod(cfgRtCls, "get_verticalSpeedFactor", false, 0x0c, 0);
  m_getInputType = FindMethod(devInfo, "get_inputType", true, -1, 0);
  m_getCachedSpeedX = FindMethod(setting, "get_controllerCachedCameraSpeedX", true, 0x0c, 0);
  m_getCachedSpeedY = FindMethod(setting, "get_controllerCachedCameraSpeedY", true, 0x0c, 0);
  m_getTimeScale = FindMethod(timeCls, "get_timeScale", true, 0x0c, 0);
  m_setTimeScale = FindMethod(timeCls, "set_timeScale", true, 0x01, 1, 0x0c);
  m_camGetFov = FindMethod(camCls, "get_fieldOfView", false, 0x0c, 0);
  m_camGetOrtho = FindMethod(camCls, "get_orthographic", false, 0x02, 0);
  m_camGetPhys = FindMethod(camCls, "get_usePhysicalProperties", false, 0x02, 0);

  if (m_onInput) {
    onInputHooked = Hook(m_onInput, "CameraManager.OnInput", (void *)OnInputHook, (void **)&origOnInput);
  }
  Log("[CAM-DIAG] init onInputHook=%d curCtrl=%d levelCtrl=%d inputCfg=%d param=%d cfgRt=%d dev=%d set=%d",
      (int)onInputHooked, m_getCurController != nullptr, levelCtrlClass != nullptr,
      m_getXDragSpeed != nullptr, m_paramGetCurrZoom != nullptr, m_cfgGetHSpeed != nullptr,
      m_getInputType != nullptr, m_getCachedSpeedX != nullptr);
}

static void ResetPeaks() {
  maxCallsPerFrame.store(0, std::memory_order_relaxed);
  peakAbsDx.store(0.f, std::memory_order_relaxed);
  peakAbsDy.store(0.f, std::memory_order_relaxed);
}

static void RequestSnapshot() { snapshotRequested.store(true, std::memory_order_release); }
static void RequestReset() { resetRequested.store(true, std::memory_order_release); }

static void CopyLastSummary(char *out, size_t outSize) {
  std::lock_guard<std::mutex> lock(summaryMutex);
  snprintf(out, outSize, "%s", lastSummary);
}

static void LogSnapshot(const char *tag, void *camMgr, void *mainCam,
                        void *brain, void *getDriverEnabled) {
  int spiSpeed = -1;
  SystemParametersInfoW(SPI_GETMOUSESPEED, 0, &spiSpeed, 0);
  int inputType = -1;
  if (m_getInputType) ReadVal(m_getInputType, nullptr, inputType);
  float timeScale = -1.f;
  if (m_getTimeScale) ReadVal(m_getTimeScale, nullptr, timeScale);
  float cachedSpdX = -1.f, cachedSpdY = -1.f;
  if (m_getCachedSpeedX) ReadVal(m_getCachedSpeedX, nullptr, cachedSpdX);
  if (m_getCachedSpeedY) ReadVal(m_getCachedSpeedY, nullptr, cachedSpdY);

  float fov = -1.f;
  bool ortho = false, phys = false;
  if (mainCam && UnityObjAlive(mainCam)) {
    if (m_camGetFov) ReadVal(m_camGetFov, mainCam, fov);
    if (m_camGetOrtho) ReadVal(m_camGetOrtho, mainCam, ortho);
    if (m_camGetPhys) ReadVal(m_camGetPhys, mainCam, phys);
  }
  int brainEn = -1;
  if (brain && getDriverEnabled && UnityObjAlive(brain)) {
    bool en = false;
    if (ReadVal(getDriverEnabled, brain, en)) brainEn = en ? 1 : 0;
  }

  const char *ctrlName = "null";
  float cfgX = -1.f, cfgY = -1.f, hFactor = -1.f, vFactor = -1.f, zoom = -1.f;
  if (camMgr && m_getCurController) {
    void *ctrl = ReadObj(m_getCurController, camMgr);
    if (ctrl && UnityObjAlive(ctrl)) {
      ctrlName = ClassNameOf(ctrl);
      if (levelCtrlClass && ClassOf(ctrl) == levelCtrlClass) {
        if (m_getCurrentConfig) {
          void *icfg = ReadObj(m_getCurrentConfig, ctrl);
          if (icfg) {
            if (m_getXDragSpeed) ReadVal(m_getXDragSpeed, icfg, cfgX);
            if (m_getYDragSpeed) ReadVal(m_getYDragSpeed, icfg, cfgY);
          }
        }
        if (m_getParam) {
          void *param = ReadObj(m_getParam, ctrl);
          if (param) {
            if (m_paramGetCurrZoom) ReadVal(m_paramGetCurrZoom, param, zoom);
            if (m_paramGetConfig) {
              void *rtCfg = ReadObj(m_paramGetConfig, param);
              if (rtCfg) {
                if (m_cfgGetHSpeed) ReadVal(m_cfgGetHSpeed, rtCfg, hFactor);
                if (m_cfgGetVSpeed) ReadVal(m_cfgGetVSpeed, rtCfg, vFactor);
              }
            }
          }
        }
      }
    }
  }

  char buf[512];
  snprintf(buf, sizeof(buf),
           "[%s] spi=%d inType=%d ts=%.2f fov=%.1f ortho=%d phys=%d brain=%d ctrl=%s "
           "drag=(%.4f,%.4f) fac=(%.3f,%.3f) spd=(%.2f,%.2f) zoom=%.2f "
           "onInput(n=%llu maxF=%u peak=%.3f,%.3f)",
           tag ? tag : "?", spiSpeed, inputType, timeScale, fov, (int)ortho, (int)phys, brainEn,
           ctrlName, cfgX, cfgY, hFactor, vFactor, cachedSpdX, cachedSpdY, zoom,
           (unsigned long long)totalCalls.load(std::memory_order_relaxed),
           maxCallsPerFrame.load(std::memory_order_relaxed),
           peakAbsDx.load(std::memory_order_relaxed),
           peakAbsDy.load(std::memory_order_relaxed));
  Log("[CAM-DIAG] %s", buf);
  std::lock_guard<std::mutex> lock(summaryMutex);
  snprintf(lastSummary, sizeof(lastSummary), "%s", buf);
}

static void OnFrameEnd(void *camMgr, void *mainCam, void *brain, void *getDriverEnabled) {
  curFrameCalls.store(0, std::memory_order_relaxed);
  if (snapshotRequested.exchange(false, std::memory_order_acq_rel)) {
    LogSnapshot("manual", camMgr, mainCam, brain, getDriverEnabled);
  }
  if (resetRequested.exchange(false, std::memory_order_acq_rel)) {
    LogSnapshot("before-reset", camMgr, mainCam, brain, getDriverEnabled);
    if (m_getTimeScale && m_setTimeScale) {
      float ts = 1.f;
      if (ReadVal(m_getTimeScale, nullptr, ts) && (ts < 0.99f || ts > 1.01f)) {
        float one = 1.f;
        void *args[] = {&one};
        InvokeRaw(m_setTimeScale, nullptr, args, nullptr);
      }
    }
    if (camMgr && m_getCurController && m_onReset && levelCtrlClass) {
      void *ctrl = ReadObj(m_getCurController, camMgr);
      if (ctrl && UnityObjAlive(ctrl) && ClassOf(ctrl) == levelCtrlClass) {
        InvokeRaw(m_onReset, ctrl, nullptr, nullptr);
      }
    }
    ResetPeaks();
    LogSnapshot("after-reset", camMgr, mainCam, brain, getDriverEnabled);
  }
}

} // namespace camera_diag
