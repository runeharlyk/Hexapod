#include <esp_log.h>
#include <esp_heap_caps.h>
#include <functional>
#include <map>
#include <mutex>
#include <optional>

#include <robot_services.h>
#include <servo_angles_wire.h>
#include <settings/settings_topics.h>
#include <communication/webserver.h>
#include <power/power_status.h>
#include <www_mount.hpp>
#include <event_bus.h>
#include <message_types.h>
#include <robot_gaits.h>

static const char *TAG = "main";

// The transport a deferred reply goes out on, found by identity: a client holds its adapter as a plain handle.
static CommAdapterBase *transportOf(const void *adapter) {
    CommAdapterBase *const transports[] = {
        &wsSocket,
        &bleAdapter,
#if FT_ENABLED(USE_SERIAL_LINK)
        &serialAdapter,
#endif
    };
    for (CommAdapterBase *transport : transports)
        if (transport == adapter) return transport;
    return nullptr;
}

// Sends the mDNS scan's reply once its query has ended, from the service task (include/mdns_scan.h).
void answerMdnsScan() {
    if (!mdnsScan.due()) return;
    // Some 2 KB, held only while it is sent: in PSRAM rather than on the service task's stack in internal RAM. Zeroed,
    // as socket_message_CorrelationResponse_init_zero is; without the memory the reply stays due for the next pass.
    void *memory = heap_caps_calloc(1, sizeof(socket_message_CorrelationResponse), MALLOC_CAP_SPIRAM);
    if (!memory) return;
    auto &res = *static_cast<socket_message_CorrelationResponse *>(memory);
    const std::optional<MdnsScan::Client> client = mdnsScan.answer(res);
    CommAdapterBase *transport = client ? transportOf(client->adapter) : nullptr;
    if (transport && !transport->offer(res, client->id))
        ESP_LOGW(TAG, "mDNS scan reply dropped: client %d takes no data now", client->id);
    heap_caps_free(memory);
}

// A state push a client could not take is sent again, as the current value, once it can (CommAdapterBase::resendDirty).
void resendDroppedState() {
    wsSocket.resendDirty();
    bleAdapter.resendDirty();
#if FT_ENABLED(USE_SERIAL_LINK)
    serialAdapter.resendDirty();
#endif
}

// A bridge holds its EventBus subscription only while some client is listening for that tag, so
// producers can skip work nobody will receive. Subscription changes arrive from every adapter task,
// so the registry and each bridge's check-then-subscribe run under one lock.
static std::mutex bridgeMutex;

static std::map<int32_t, std::function<void(bool)>> &bridges() {
    static std::map<int32_t, std::function<void(bool)>> registry;
    return registry;
}

bool anyoneListening(int32_t tag) {
    return wsSocket.hasSubscribers(tag) || bleAdapter.hasSubscribers(tag)
#if FT_ENABLED(USE_SERIAL_LINK)
           || serialAdapter.hasSubscribers(tag)
#endif
        ;
}

bool anyClientConnected() {
    return wsSocket.hasClient() || bleAdapter.hasClient()
#if FT_ENABLED(USE_SERIAL_LINK)
           || serialAdapter.hasClient()
#endif
        ;
}

static void refreshBridge(int32_t tag) {
    std::lock_guard<std::mutex> lock(bridgeMutex);
    auto it = bridges().find(tag);
    if (it != bridges().end()) it->second(anyoneListening(tag));
}

template <typename Msg, typename Bus = EventBus<Msg>, typename Fn>
static void addBridge(int32_t tag, Fn fn) {
    static typename Bus::Handle handle;
    std::lock_guard<std::mutex> lock(bridgeMutex);
    bridges()[tag] = [fn, tag](bool wanted) {
        if (wanted == handle.valid()) return;
        ESP_LOGD(TAG, "bridge tag %d %s", (int)tag, wanted ? "attached" : "detached");
        if (wanted)
            handle = Bus::subscribe(fn);
        else
            handle.unsubscribe();
    };
}

template <typename ProtoT, typename Bus = EventBus<ProtoT>>
static void observeStatus() {
    addBridge<ProtoT, Bus>(MessageTraits<ProtoT>::tag, [](const ProtoT &s) { emitAll(s); });
}

// A status no one has published yet is its idle value, the zero of its message (OTA_IDLE, ANIM_IDLE, and TRI_GATE and
// STANCE_DEFAULT, the gait and the stance MotionService starts in), so every state topic has a value from boot.
template <typename ProtoT, typename Bus = EventBus<ProtoT>>
static ProtoT latestOr(ProtoT idle) {
    ProtoT latest;
    return Bus::peek(latest) ? latest : idle;
}

// What a subscribe to each topic is answered with (communication/topics.h). The snapshots read the owners the bridges
// above push from, as the replies do; none waits on an EventBus worker, and no owner pushes while holding a lock its
// snapshot takes: MotionInbox and the status services publish to the EventBus, never to an adapter, and the settings
// services push after their update has released the lock (settings/settings_topics.h).
static constexpr Topic TOPICS[] = {
    {MessageTraits<socket_message_IMUData>::tag, TopicKind::STREAM, nullptr},
    {MessageTraits<socket_message_ModeData>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) {
         socket_message_ModeData mode = socket_message_ModeData_init_zero;
         mode.mode = static_cast<socket_message_ModesEnum>(robot.motion().appliedMode());
         mode.handheld = robot.motion().handheldDriving();
         sink.put(mode);
     }},
    {MessageTraits<socket_message_AnalyticsData>::tag, TopicKind::STREAM, nullptr},
    {MessageTraits<socket_message_GaitData>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) {
         // The gait last asked for, which the bridge pushes too; MotionService::begin() publishes the one it starts in.
         socket_message_GaitData gait = socket_message_GaitData_init_zero;
         gait.gait = static_cast<socket_message_GaitEnum>(latestOr<GaitMsg>({STARTING_GAIT}).gait);
         sink.put(gait);
     }},
    {MessageTraits<socket_message_StanceData>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) {
         // The stance the control task took last, which the bridge pushes; MotionService::begin() publishes the one it
         // starts in.
         socket_message_StanceData stance = socket_message_StanceData_init_zero;
         stance.stance =
             static_cast<socket_message_StanceEnum>(latestOr<StanceMsg, StanceBus>({Stance::DEFAULT}).stance);
         sink.put(stance);
     }},
    {MessageTraits<socket_message_AnglesData>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) {
         // The angles the motion published last, which IDLE publishes as it is entered and after each write; none, an
         // empty list, before the motion first drives the servos or enters IDLE, and while every servo is limp.
         ServoAnglesMsg latest;
         sink.put(EventBus<ServoAnglesMsg>::peek(latest)
                      ? anglesData(latest)
                      : socket_message_AnglesData(socket_message_AnglesData_init_zero));
     }},
    {MessageTraits<api_WifiStatus>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) {
         api_WifiStatus status = api_WifiStatus_init_zero;
         WiFiService::statusProto(status);
         sink.put(status);
     }},
    {MessageTraits<api_APStatus>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) {
         api_APStatus status = api_APStatus_init_zero;
         apService.statusProto(status);
         sink.put(status);
     }},
    {MessageTraits<socket_message_OtaStatusData>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) {
         sink.put(latestOr<socket_message_OtaStatusData>(socket_message_OtaStatusData_init_zero));
     }},
    {MessageTraits<socket_message_AnimationStatus>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) {
         sink.put(latestOr<socket_message_AnimationStatus>(socket_message_AnimationStatus_init_zero));
     }},
    {MessageTraits<socket_message_TelemetryBatch>::tag, TopicKind::STREAM, nullptr},
    {MessageTraits<socket_message_LidarScan>::tag, TopicKind::STREAM, nullptr},
    {MessageTraits<socket_message_GoalStatus>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) { sink.put(robot.motion().goalStatus()); }},
    {MessageTraits<api_ServoSettings>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) { settings_topics::snapshot(servoSettingsService, sink); }},
    {MessageTraits<api_PeripheralSettings>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) { settings_topics::snapshot(peripheralSettingsService, sink); }},
    {MessageTraits<api_WifiSettings>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) { settings_topics::snapshot(wifiService, sink); }},
    {MessageTraits<api_APSettings>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) { settings_topics::snapshot(apService, sink); }},
    {MessageTraits<api_MDNSSettings>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) { settings_topics::snapshot(mdnsService, sink); }},
    {MessageTraits<api_CameraSettings>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) { settings_topics::snapshot(cameraSettingsService, sink); }},
    {MessageTraits<socket_message_PowerStatus>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) {
         sink.put(latestOr<socket_message_PowerStatus, PowerStatusBus>(socket_message_PowerStatus_init_zero));
     }},
    {MessageTraits<api_MappingSettings>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) { settings_topics::snapshot(mappingSettingsService, sink); }},
    {MessageTraits<socket_message_MappingStatus>::tag, TopicKind::STATE,
     [](SnapshotSink &sink) {
         socket_message_MappingStatus status;
         mappingService.status(status);
         sink.put(status);
     }},
    {MessageTraits<socket_message_MapPose>::tag, TopicKind::STREAM, nullptr},
};
static_assert(servesEveryTopic(TOPICS), "TOPICS serves every topic of TOPIC_KINDS, a snapshot for each state");

void setupComm() {
    registerHandlers(wsSocket);
    registerHandlers(bleAdapter);
    wsSocket.setTopics(TOPICS);
    bleAdapter.setTopics(TOPICS);
#if FT_ENABLED(USE_SERIAL_LINK)
    registerHandlers(serialAdapter);
    serialAdapter.setTopics(TOPICS);
    serialAdapter.onSubscriptionChange(refreshBridge);
#endif

    wsSocket.onSubscriptionChange(refreshBridge);
    bleAdapter.onSubscriptionChange(refreshBridge);

    addBridge<ServoAnglesMsg>(MessageTraits<socket_message_AnglesData>::tag,
                              [](const ServoAnglesMsg &a) { emitAll(anglesData(a)); });

    addBridge<IMUAnglesMsg>(MessageTraits<socket_message_IMUData>::tag, [](const IMUAnglesMsg &m) {
        socket_message_IMUData out = socket_message_IMUData_init_zero;
        out.x = m.rpy[0];
        out.y = m.rpy[1];
        out.z = m.rpy[2];
        out.heading = m.heading;
        emitAll(out);
    });

    // Mode and gait also change from the ESP-NOW controller and from other clients, so every
    // change is pushed rather than assumed to originate from the viewing app. The mode pushed is the
    // one MotionService reports applied, so a client that waits for it finds the robot in it; a
    // request, a borrow or a hand-back is only a question to MotionService.
    addBridge<ModeMsg>(MessageTraits<socket_message_ModeData>::tag, [](const ModeMsg &m) {
        if (m.kind != ModeMsgKind::APPLIED) return;
        socket_message_ModeData out = socket_message_ModeData_init_zero;
        out.mode = static_cast<socket_message_ModesEnum>(m.mode);
        out.handheld = robot.motion().handheldDriving();
        emitAll(out);
    });

    addBridge<GaitMsg>(MessageTraits<socket_message_GaitData>::tag, [](const GaitMsg &g) {
        socket_message_GaitData out = socket_message_GaitData_init_zero;
        out.gait = static_cast<socket_message_GaitEnum>(g.gait);
        emitAll(out);
    });

    addBridge<StanceMsg, StanceBus>(MessageTraits<socket_message_StanceData>::tag, [](const StanceMsg &s) {
        socket_message_StanceData out = socket_message_StanceData_init_zero;
        out.stance = static_cast<socket_message_StanceEnum>(s.stance);
        emitAll(out);
    });

    observeStatus<socket_message_OtaStatusData>();
    observeStatus<api_WifiStatus>();
    observeStatus<api_APStatus>();
    observeStatus<socket_message_AnimationStatus>();
    observeStatus<socket_message_GoalStatus, GoalStatusBus>();
    observeStatus<socket_message_PowerStatus, PowerStatusBus>();
    observeStatus<socket_message_MappingStatus, mapping::MappingStatusBus>();
    observeStatus<socket_message_MapPose, mapping::MapPoseBus>();

    // No EventBus: its workers run above the control task on the control task's core, so the lidar's task sends itself.
    lidar.begin([](const socket_message_LidarScan &scan) { emitAll(scan); },
                [](const ld500::Packet &packet, int64_t arrivalUs) { mappingService.addPacket(packet, arrivalUs); });
    {
        std::lock_guard<std::mutex> lock(bridgeMutex);
        bridges()[MessageTraits<socket_message_LidarScan>::tag] = [](bool wanted) { lidar.setListening(wanted); };
    }

    // Every stored change to a settings group is pushed, whichever client or task made it.
    settings_topics::pushOnChange(servoSettingsService, [](const api_ServoSettings &s) { emitAll(s); });
    settings_topics::pushOnChange(peripheralSettingsService, [](const api_PeripheralSettings &s) { emitAll(s); });
    settings_topics::pushOnChange(wifiService, [](const api_WifiSettings &s) { emitAll(s); });
    settings_topics::pushOnChange(apService, [](const api_APSettings &s) { emitAll(s); });
    settings_topics::pushOnChange(mdnsService, [](const api_MDNSSettings &s) { emitAll(s); });
    settings_topics::pushOnChange(cameraSettingsService, [](const api_CameraSettings &s) { emitAll(s); });
    settings_topics::pushOnChange(mappingSettingsService, [](const api_MappingSettings &s) { emitAll(s); });

    // A client that leaves ends the goal it asked for, and nobody keeps its walk over the map going; losing the last
    // client on every transport stops an animation, so nothing walks or plays unattended.
    const auto onClientGone = [](const CommAdapterBase *adapter, int clientId) {
        robot.goalClientGone({adapter, clientId});
        mappingService.clientGone({adapter, clientId});
        mdnsScan.clientGone({adapter, clientId});
        if (!anyClientConnected()) robot.animationControlLost();
    };
    // Any frame keeps a goal's owner alive; one that falls silent loses its goal (MotionService::ownerHeard), or its
    // walk over the map (mapping::RoomWalk::clientHeard).
    const auto onClientHeard = [](const CommAdapterBase *adapter, int clientId) {
        robot.goalOwnerHeard({adapter, clientId});
        mappingService.clientHeard({adapter, clientId});
    };
    wsSocket.onClientGone(onClientGone);
    bleAdapter.onClientGone(onClientGone);
    wsSocket.onClientHeard(onClientHeard);
    bleAdapter.onClientHeard(onClientHeard);
#if FT_ENABLED(USE_SERIAL_LINK)
    serialAdapter.onClientGone(onClientGone);
    serialAdapter.onClientHeard(onClientHeard);
#endif

    // Transports start only once every bridge exists, so an early subscription finds its bridge.
#if FT_ENABLED(USE_SERIAL_LINK)
    serialAdapter.begin();
#endif
    wsSocket.begin();
    // Last of all routes: httpd matches with wildcards and refuses a handler that an earlier one
    // already matches, so a GET "/*" registered before "/api/ws" made every WebSocket upgrade a 404.
    mountWebApp(server);

    bleAdapter.begin();
}
