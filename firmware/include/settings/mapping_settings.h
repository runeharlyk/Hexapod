#pragma once

#include <platform_shared/api.pb.h>
#include <template/state_result.h>

using MappingSettings = api_MappingSettings;

inline MappingSettings MappingSettings_defaults() { return api_MappingSettings_init_zero; }

inline void MappingSettings_read(const MappingSettings &settings, MappingSettings &proto) { proto = settings; }

inline StateUpdateResult MappingSettings_update(const MappingSettings &proto, MappingSettings &settings) {
    if (proto.walk_without_app == settings.walk_without_app && proto.no_open_stairs == settings.no_open_stairs)
        return StateUpdateResult::UNCHANGED;
    settings = proto;
    return StateUpdateResult::CHANGED;
}
