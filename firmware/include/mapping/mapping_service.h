#pragma once

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <freertos/task.h>
#include <atomic>
#include <mutex>
#include <new>

#include <ground/ground_service.h>
#include <hexapod.h>
#include <lidar/lidar_service.h>
#include <mapping/room_walk.h>
#include <utils/heap_log.h>

// Where the lidar's scan plane turns, in mm in the body frame of docs/conventions.md.
#ifndef LIDAR_X_MM
#define LIDAR_X_MM 0
#endif
#ifndef LIDAR_Y_MM
#define LIDAR_Y_MM -50
#endif
#ifndef LIDAR_Z_MM
#define LIDAR_Z_MM 80
#endif

/**
 * The robot's mapping on a task of its own, on core 0 below everything there but the idle task: a scan costs it far
 * more than a tick of the control loop lasts. The map, some 1.8 MB, and the task are made when a client first starts
 * the mapping, in PSRAM, so the task must never touch flash.
 */
class MappingService {
  public:
    MappingService(Hexapod &robot, LidarService &lidar, GroundService &ground)
        : _robot(robot), _lidar(lidar), _ground(ground) {}

    // From any task. False when there is no memory for the map.
    bool start() {
        if (!make()) return false;
        _walk.load()->setMapping(true);
        _lidar.setMapping(true);
        lookAtGround(true);
        wake();
        return true;
    }

    void stop() {
        _lidar.setMapping(false);
        lookAtGround(false);
        if (mapping::RoomWalk *walk = _walk) walk->setMapping(false);
        wake();
    }

    void clear() {
        if (mapping::RoomWalk *walk = _walk) walk->clearMap();
        wake();
    }

    mapping::RoomWalk::Answer goTo(const mapping::Point &goal, GoalOwner client) {
        mapping::RoomWalk *walk = _walk;
        return walk ? walk->goTo(goal, client) : mapping::RoomWalk::Answer {409, "The robot has no map"};
    }

    void configure(bool walksWithoutApp, bool noOpenStairs) {
        std::lock_guard<std::mutex> lock(_making);
        _walksWithoutApp = walksWithoutApp;
        _noOpenStairs = noOpenStairs;
        if (mapping::RoomWalk *walk = _walk) configure(*walk);
    }

    void clientHeard(GoalOwner client) {
        if (mapping::RoomWalk *walk = _walk) walk->clientHeard(client);
    }
    void clientGone(GoalOwner client) {
        if (mapping::RoomWalk *walk = _walk) walk->clientGone(client);
    }

    void status(socket_message_MappingStatus &out) const {
        if (const mapping::RoomWalk *walk = _walk)
            out = walk->status();
        else
            out = socket_message_MappingStatus_init_zero;
    }

    void tiles(const socket_message_MapTilesGet &wanted, socket_message_MapTiles &out) const {
        if (const mapping::RoomWalk *walk = _walk)
            walk->tiles().get(wanted.since, wanted.from, out);
        else
            out = socket_message_MapTiles_init_zero;
    }

    // The control task, after a tick that began at `startUs`.
    void noteMotion(int64_t startUs) {
        if (mapping::RoomWalk *walk = _walk) walk->noteMotion(startUs);
    }

    // The lidar's task.
    void addPacket(const ld500::Packet &packet, int64_t arrivalUs) {
        if (mapping::RoomWalk *walk = _walk) walk->addPacket(packet, arrivalUs);
    }

    // The ground sensor's task.
    void addLook(const mapping::GroundLook &look) {
        if (mapping::RoomWalk *walk = _walk) walk->addLook(look);
    }

  private:
    static constexpr const char *TAG = "Mapping";
    static constexpr uint32_t STACK = 8192;
    static constexpr TickType_t LOOK = pdMS_TO_TICKS(10);

    void lookAtGround(bool looks) {
        if constexpr (GroundService::FITTED) {
            std::lock_guard<std::mutex> lock(_making);
            _ground.setMapping(looks);
        }
    }

    bool make() {
        std::lock_guard<std::mutex> lock(_making);
        if (_task) return true;
        logHeap("before mapping");
        if (!_walk && !makeWalk()) return false;
        if (xTaskCreatePinnedToCoreWithCaps(run, "mapping", STACK, this, 1, &_task, 0, MALLOC_CAP_SPIRAM) != pdPASS) {
            ESP_LOGE(TAG, "task not started");
            return false;
        }
        logHeap("mapping");
        return true;
    }

    bool makeWalk() {
        void *memory = heap_caps_malloc(sizeof(mapping::RoomWalk), MALLOC_CAP_SPIRAM);
        if (!memory) {
            ESP_LOGE(TAG, "no %u bytes of PSRAM for the map", (unsigned)sizeof(mapping::RoomWalk));
            return false;
        }
        mapping::RobotShape shape {.lidar = {.x = LIDAR_X_MM / 1000.0f,
                                             .y = LIDAR_Y_MM / 1000.0f,
                                             .z = LIDAR_Z_MM / 1000.0f,
                                             .zeroDeg100 = board::BOARD.lidarMountingDeg * 100}};
        if constexpr (GroundService::FITTED)
            shape.ground = mapping::GroundMount {.x = TOF_X_MM / 1000.0f,
                                                 .y = TOF_Y_MM / 1000.0f,
                                                 .z = TOF_Z_MM / 1000.0f,
                                                 .down = TOF_DOWN_DEG * mapping::PI / 180,
                                                 .quarterTurns = TOF_QUARTER_TURNS};
        // A search lasts seconds; the idle task, which the task watchdog watches, gets a turn within it.
        auto *walk = new (memory) mapping::RoomWalk(_robot, shape, [] { vTaskDelay(1); });
        configure(*walk);
        _walk = walk;
        return true;
    }

    void configure(mapping::RoomWalk &walk) const {
        walk.setWalksWithoutApp(_walksWithoutApp);
        walk.setNoOpenStairs(_noOpenStairs);
    }

    void wake() {
        if (_task) xTaskNotifyGive(_task);
    }

    static void run(void *self) { static_cast<MappingService *>(self)->loop(); }

    void loop() {
        mapping::RoomWalk &walk = *_walk.load();
        for (;;) {
            walk.step();
            ulTaskNotifyTake(pdTRUE, walk.mapping() ? LOOK : portMAX_DELAY);
        }
    }

    Hexapod &_robot;
    LidarService &_lidar;
    GroundService &_ground;
    std::mutex _making;
    bool _walksWithoutApp = false, _noOpenStairs = false;
    std::atomic<mapping::RoomWalk *> _walk {nullptr};
    TaskHandle_t _task = nullptr;
};
