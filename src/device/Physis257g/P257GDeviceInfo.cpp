// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P257GDeviceInfo.hpp"
#include "P257GDevice.hpp"
#include "common/DevicePids.hpp"
#include "utils/Utils.hpp"
#if defined(BUILD_USB_PAL)
#include "usb/UsbPortGroup.hpp"
#endif

#include <algorithm>

namespace libobsensor {
P257GDeviceInfo::P257GDeviceInfo(const SourcePortInfoList groupedInfoList) {
    auto portInfo = std::dynamic_pointer_cast<const USBSourcePortInfo>(groupedInfoList.front());

    name_     = "Physis 257g";
    fullName_ = "Orbbec " + name_;

    pid_                = portInfo->pid;
    vid_                = portInfo->vid;
    uid_                = portInfo->uid;
    deviceSn_           = portInfo->serial;
    connectionType_     = portInfo->connSpec;
    sourcePortInfoList_ = groupedInfoList;
}

P257GDeviceInfo::~P257GDeviceInfo() noexcept {}

std::shared_ptr<IDevice> P257GDeviceInfo::createDevice(OBDeviceAccessMode accessMode) const {
    (void)accessMode;  // access control is unsupported
    return std::make_shared<P257GDevice>(shared_from_this());
}

#if defined(BUILD_USB_PAL)
std::vector<std::shared_ptr<IDeviceEnumInfo>> P257GDeviceInfo::pickDevices(const SourcePortInfoList infoList) {
    std::vector<std::shared_ptr<IDeviceEnumInfo>> p257gDeviceInfos;

    auto remainder = FilterUSBPortInfoByVidPid(infoList, ORBBEC_DEVICE_VID, P257GDevPids);

    auto groups = utils::groupVector<std::shared_ptr<const SourcePortInfo>>(remainder, GroupUSBSourcePortByUrl);
    auto iter   = groups.begin();

    while(iter != groups.end()) {
        if(iter->size() >= 1) {
            auto info = std::make_shared<P257GDeviceInfo>(*iter);
            p257gDeviceInfos.push_back(info);
        }
        iter++;
    }

    return p257gDeviceInfos;
}
#endif
}  // namespace libobsensor
