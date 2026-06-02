#include "server_provider.hpp"
#include <cstring>
#include <openvr_driver.h>

static ServerProvider g_serverProvider;

// SteamVR entry point
extern "C" __declspec(dllexport) void *HmdDriverFactory(const char *pInterfaceName, int *pReturnCode) {
    if (pInterfaceName != nullptr &&
        std::strcmp(pInterfaceName, vr::IServerTrackedDeviceProvider_Version) == 0) {
        if (pReturnCode) {
            *pReturnCode = vr::VRInitError_None;
        }

        return &g_serverProvider;
    }

    if (pReturnCode) {
        *pReturnCode = vr::VRInitError_Init_InterfaceNotFound;
    }

    return nullptr;
}
