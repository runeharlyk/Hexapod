#pragma once

#include <string>

#include <filesystem.h>
#include <mapping/mapping_service.h>
#include <settings/mapping_settings.h>
#include <template/stateful_persistence.h>
#include <template/stateful_service.h>

// Persists the settings of the walk over the map, and hands them to it at boot and after every change.
class MappingSettingsService : public StatefulService<MappingSettings> {
  public:
    explicit MappingSettingsService(MappingService &mapping)
        : _mapping(mapping),
          _persistence(MappingSettings_read, MappingSettings_update, this, MAPPING_SETTINGS_FILE,
                       api_MappingSettings_fields, api_MappingSettings_size, MappingSettings_defaults()) {
        addUpdateHandler([this](const std::string &) { apply(); });
    }

    void begin() {
        _persistence.readFromFS();
        apply();
    }

  private:
    void apply() { _mapping.configure(state().walk_without_app, state().no_open_stairs); }

    MappingService &_mapping;
    FSPersistencePB<MappingSettings> _persistence;
};
