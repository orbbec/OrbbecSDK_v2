// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P157GDeviceInfo.hpp"
#include "P157GDevice.hpp"
#include "common/DevicePids.hpp"
#include "utils/Utils.hpp"
#if defined(BUILD_USB_PAL)
#include "usb/UsbPortGroup.hpp"
#endif

#include <algorithm>

namespace libobsensor {
P157GDeviceInfo::P157GDeviceInfo(const SourcePortInfoList groupedInfoList) {
    auto portInfo = std::dynamic_pointer_cast<const USBSourcePortInfo>(groupedInfoList.front());

    name_     = "Physis 157g";
    fullName_ = "Orbbec " + name_;

    pid_                = portInfo->pid;
    vid_                = portInfo->vid;
    uid_                = portInfo->uid;
    deviceSn_           = portInfo->serial;
    connectionType_     = portInfo->connSpec;
    sourcePortInfoList_ = groupedInfoList;
}

P157GDeviceInfo::~P157GDeviceInfo() noexcept {}

std::shared_ptr<IDevice> P157GDeviceInfo::createDevice(OBDeviceAccessMode accessMode) const {
    (void)accessMode;  // access control is unsupported
    return std::make_shared<P157GDevice>(shared_from_this());
}

#if defined(BUILD_USB_PAL)
std::vector<std::shared_ptr<IDeviceEnumInfo>> P157GDeviceInfo::pickDevices(const SourcePortInfoList infoList) {
    std::vector<std::shared_ptr<IDeviceEnumInfo>> p157gDeviceInfos;

    auto remainder = FilterUSBPortInfoByVidPid(infoList, ORBBEC_DEVICE_VID, P157GDevPids);

    auto groups    = utils::groupVector<std::shared_ptr<const SourcePortInfo>>(remainder, GroupUSBSourcePortByUrl);
    auto iter      = groups.begin();

    while(iter != groups.end()) {
        // P157G is a single color camera, requires at least 1 port
        if(iter->size() >= 1) {
            auto info = std::make_shared<P157GDeviceInfo>(*iter);
            p157gDeviceInfos.push_back(info);
        }
        iter++;
    }

    return p157gDeviceInfos;
}
#endif

}  // namespace libobsensor
