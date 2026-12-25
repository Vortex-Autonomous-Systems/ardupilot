#pragma once

#include "AP_DDS_config.h"

#if AP_DDS_ENABLED

#include "uxr/client/client.h"
#include "ucdr/microcdr.h"

#if AP_DDS_GLOBAL_POS_CTRL_ENABLED
#include "ardupilot_msgs/msg/GlobalPosition.h"
#endif // AP_DDS_GLOBAL_POS_CTRL_ENABLED
#if AP_DDS_TIME_PUB_ENABLED
#include "builtin_interfaces/msg/Time.h"
#endif // AP_DDS_TIME_PUB_ENABLED
#if AP_DDS_NAVSATFIX_PUB_ENABLED
#include "sensor_msgs/msg/NavSatFix.h"
#include <AP_GPS/AP_GPS_config.h>
#endif // AP_DDS_NAVSATFIX_PUB_ENABLED
#if AP_DDS_NEEDS_TRANSFORMS
#include "tf2_msgs/msg/TFMessage.h"
#endif // AP_DDS_NEEDS_TRANSFORMS
#if AP_DDS_BATTERY_STATE_PUB_ENABLED
#include "sensor_msgs/msg/BatteryState.h"
#endif // AP_DDS_BATTERY_STATE_PUB_ENABLED
#if AP_DDS_IMU_PUB_ENABLED
#include "sensor_msgs/msg/Imu.h"
#endif // AP_DDS_IMU_PUB_ENABLED
#if AP_DDS_STATUS_PUB_ENABLED
#include "ardupilot_msgs/msg/Status.h"
#endif // AP_DDS_STATUS_PUB_ENABLED
#if AP_DDS_COMPANION_CONTROL_ENABLED
#include "ardupilot_msgs/msg/AttitudeSetpoint.h"
#include "ardupilot_msgs/msg/CompanionHeartbeat.h"
#include "ardupilot_msgs/msg/ControlStatus.h"
#include "ardupilot_msgs/msg/TrajectorySetpoint.h"
#endif // AP_DDS_COMPANION_CONTROL_ENABLED
#if AP_DDS_LOCAL_POSE_PUB_ENABLED
#include "geometry_msgs/msg/PoseStamped.h"
#endif // AP_DDS_LOCAL_POSE_PUB_ENABLED
#if AP_DDS_NEEDS_TWIST
#include "geometry_msgs/msg/TwistStamped.h"
#endif // AP_DDS_NEEDS_TWIST
#if AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED
#include "geographic_msgs/msg/GeoPointStamped.h"
#endif // AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED
#if AP_DDS_AIRSPEED_PUB_ENABLED
#include "ardupilot_msgs/msg/Airspeed.h"
#endif // AP_DDS_AIRSPEED_PUB_ENABLED
#if AP_DDS_RC_PUB_ENABLED
#include "ardupilot_msgs/msg/Rc.h"
#endif // AP_DDS_RC_PUB_ENABLED
#if AP_DDS_GEOPOSE_PUB_ENABLED
#include "geographic_msgs/msg/GeoPoseStamped.h"
#endif // AP_DDS_GEOPOSE_PUB_ENABLED
#if AP_DDS_CLOCK_PUB_ENABLED
#include "rosgraph_msgs/msg/Clock.h"
#endif // AP_DDS_CLOCK_PUB_ENABLED
#if AP_DDS_PARAMETER_SERVER_ENABLED
#include "rcl_interfaces/srv/SetParameters.h"
#include "rcl_interfaces/msg/Parameter.h"
#include "rcl_interfaces/msg/SetParametersResult.h"
#include "rcl_interfaces/msg/ParameterValue.h"
#include "rcl_interfaces/msg/ParameterType.h"
#include "rcl_interfaces/srv/GetParameters.h"
#endif //AP_DDS_PARAMETER_SERVER_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/Scheduler.h>
#include <AP_HAL/Semaphores.h>

#include "fcntl.h"

#include <AP_Logger/AP_Logger_config.h>
#include <AP_Param/AP_Param.h>

#include "AP_DDS_Entity_Gate.h"
#include "AP_DDS_Estimate.h"
#include "AP_DDS_Link_Count.h"
#include "AP_DDS_Stream_Watch.h"
#include "AP_DDS_Text_Limit.h"

#define DDS_MTU             512
#define DDS_STREAM_HISTORY  8
#define DDS_BUFFER_SIZE     DDS_MTU * DDS_STREAM_HISTORY

#if AP_DDS_UDP_ENABLED
#include <AP_HAL/utility/Socket.h>
#include <AP_Networking/AP_Networking_address.h>
#endif

extern const AP_HAL::HAL& hal;

class AP_DDS_Client
{

private:

    AP_Int8 enabled;

    // Serial Allocation
    uxrSession session; //Session
    bool is_using_serial; // true when using serial transport

    // input and output stream
    uint8_t *input_reliable_stream;
    uint8_t *output_reliable_stream;
    uxrStreamId reliable_in;
    uxrStreamId reliable_out;

    // Outgoing Sensor and AHRS data

    //! @brief The state of the estimate of the AHRS. The caller holds its semaphore
    static AP_DDS_Estimate::Input estimate_state() WARN_IF_UNUSED;

#if AP_DDS_TIME_PUB_ENABLED
    builtin_interfaces_msg_Time time_topic;
    // The last ms timestamp AP_DDS wrote a Time message
    uint64_t last_time_time_ms;
    //! @brief Serialize the current time state and publish to the IO stream(s)
    void write_time_topic();
    static void update_topic(builtin_interfaces_msg_Time& msg);
#endif // AP_DDS_TIME_PUB_ENABLED

#if AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED
    geographic_msgs_msg_GeoPointStamped gps_global_origin_topic;
    // The last ms timestamp AP_DDS wrote a gps global origin message
    uint64_t last_gps_global_origin_time_ms;
    //! @brief Serialize the current gps global origin and publish to the IO stream(s)
    void write_gps_global_origin_topic();
    static bool update_topic(geographic_msgs_msg_GeoPointStamped& msg) WARN_IF_UNUSED;
# endif // AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED

#if AP_DDS_GOAL_PUB_ENABLED
    geographic_msgs_msg_GeoPointStamped goal_topic;
    // The last ms timestamp AP_DDS wrote a goal message
    uint64_t last_goal_time_ms;
    //! @brief Serialize the current goal and publish to the IO stream(s)
    void write_goal_topic();
    bool update_topic_goal(geographic_msgs_msg_GeoPointStamped& msg);
    geographic_msgs_msg_GeoPointStamped prev_goal_msg;
#endif // AP_DDS_GOAL_PUB_ENABLED

#if AP_DDS_GEOPOSE_PUB_ENABLED
    geographic_msgs_msg_GeoPoseStamped geo_pose_topic;
    // The last ms timestamp AP_DDS wrote a GeoPose message
    uint64_t last_geo_pose_time_ms;
    //! @brief Serialize the current geo_pose and publish to the IO stream(s)
    void write_geo_pose_topic();
    static bool update_topic(geographic_msgs_msg_GeoPoseStamped& msg) WARN_IF_UNUSED;
#endif // AP_DDS_GEOPOSE_PUB_ENABLED

#if AP_DDS_LOCAL_POSE_PUB_ENABLED
    geometry_msgs_msg_PoseStamped local_pose_topic;
    // The last ms timestamp AP_DDS wrote a Local Pose message
    uint64_t last_local_pose_time_ms;
    //! @brief Serialize the current local_pose and publish to the IO stream(s)
    void write_local_pose_topic();
    static bool update_topic(geometry_msgs_msg_PoseStamped& msg) WARN_IF_UNUSED;
#endif // AP_DDS_LOCAL_POSE_PUB_ENABLED

#if AP_DDS_LOCAL_VEL_PUB_ENABLED
    geometry_msgs_msg_TwistStamped tx_local_velocity_topic;
    // The last ms timestamp AP_DDS wrote a Local Velocity message
    uint64_t last_local_velocity_time_ms;
    //! @brief Serialize the current local velocity and publish to the IO stream(s)
    void write_tx_local_velocity_topic();
    static bool update_topic(geometry_msgs_msg_TwistStamped& msg) WARN_IF_UNUSED;
#endif // AP_DDS_LOCAL_VEL_PUB_ENABLED

#if AP_DDS_AIRSPEED_PUB_ENABLED
    ardupilot_msgs_msg_Airspeed tx_local_airspeed_topic;
    // The last ms timestamp AP_DDS wrote a airspeed message
    uint64_t last_airspeed_time_ms;
    //! @brief Serialize the current local airspeed and publish to the IO stream(s)
    void write_tx_local_airspeed_topic();
    static bool update_topic(ardupilot_msgs_msg_Airspeed& msg);
#endif //AP_DDS_AIRSPEED_PUB_ENABLED

#if AP_DDS_RC_PUB_ENABLED
    ardupilot_msgs_msg_Rc tx_local_rc_topic;
    // The last ms timestamp AP_DDS wrote a rc message
    uint64_t last_rc_time_ms;
    //! @brief Serialize the current local rc and publish to the IO stream(s)
    void write_tx_local_rc_topic();
    static bool update_topic(ardupilot_msgs_msg_Rc& msg);
#endif //AP_DDS_RC_PUB_ENABLED

#if AP_DDS_BATTERY_STATE_PUB_ENABLED
    sensor_msgs_msg_BatteryState battery_state_topic;
    // The last ms timestamp AP_DDS wrote a BatteryState message
    uint64_t last_battery_state_time_ms;
    //! @brief Serialize the current nav_sat_fix state and publish it to the IO stream(s)
    void write_battery_state_topic();
    static void update_topic(sensor_msgs_msg_BatteryState& msg, const uint8_t instance);
#endif // AP_DDS_BATTERY_STATE_PUB_ENABLED

#if AP_DDS_NAVSATFIX_PUB_ENABLED
    sensor_msgs_msg_NavSatFix nav_sat_fix_topic;
    // The last ms timestamp AP_DDS wrote a NavSatFix message
    uint64_t last_nav_sat_fix_time_ms[GPS_MAX_INSTANCES];
    //! @brief Serialize the current nav_sat_fix state and publish to the IO stream(s)
    void write_nav_sat_fix_topic();
    bool update_topic(sensor_msgs_msg_NavSatFix& msg, const uint8_t instance) WARN_IF_UNUSED;
#endif // AP_DDS_NAVSATFIX_PUB_ENABLED

#if AP_DDS_IMU_PUB_ENABLED
    sensor_msgs_msg_Imu imu_topic;
    // The last ms timestamp AP_DDS wrote an IMU message
    uint64_t last_imu_time_ms;
    static void update_topic(sensor_msgs_msg_Imu& msg);
    //! @brief Serialize the current IMU data and publish to the IO stream(s)
    void write_imu_topic();
#endif // AP_DDS_IMU_PUB_ENABLED

#if AP_DDS_CLOCK_PUB_ENABLED
    rosgraph_msgs_msg_Clock clock_topic;
    // The last ms timestamp AP_DDS wrote a Clock message
    uint64_t last_clock_time_ms;
    //! @brief Serialize the current clock and publish to the IO stream(s)
    void write_clock_topic();
    static void update_topic(rosgraph_msgs_msg_Clock& msg);
#endif // AP_DDS_CLOCK_PUB_ENABLED

#if AP_DDS_STATUS_PUB_ENABLED
    ardupilot_msgs_msg_Status status_topic;
    bool update_topic(ardupilot_msgs_msg_Status& msg);
    // The last ms timestamps AP_DDS wrote/checked/published a status message
    uint64_t last_status_check_time_ms;
    uint64_t last_status_publish_time_ms;
    // last status values;
    ardupilot_msgs_msg_Status last_status_msg_;
    //! @brief Serialize the current status and publish to the IO stream(s)
    void write_status_topic();
#endif // AP_DDS_STATUS_PUB_ENABLED

#if AP_DDS_COMPANION_CONTROL_ENABLED
    ardupilot_msgs_msg_ControlStatus control_status_topic;
    // fill the control status, returns true if it should be published now
    bool update_topic(ardupilot_msgs_msg_ControlStatus& msg);
    // The last ms timestamp AP_DDS wrote a control status message
    uint64_t last_control_status_time_ms;
    // The last ms timestamp AP_DDS looked at the control status for a change
    uint64_t last_control_status_check_time_ms;
    // change counter at the time of the last published control status
    uint16_t last_control_status_change_count;
    bool control_status_published;
    //! @brief Serialize the control status and publish to the IO stream(s)
    void write_control_status_topic();
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

#if AP_DDS_STATIC_TF_PUB_ENABLED
    // outgoing transforms
    tf2_msgs_msg_TFMessage tx_static_transforms_topic;
    //! @brief Serialize the static transforms and publish to the IO stream(s)
    void write_static_transforms();
    static void populate_static_transforms(tf2_msgs_msg_TFMessage& msg);
#endif // AP_DDS_STATIC_TF_PUB_ENABLED

#if AP_DDS_VEL_CTRL_ENABLED
    // incoming REP147 velocity control
    static geometry_msgs_msg_TwistStamped rx_velocity_control_topic;
#endif // AP_DDS_VEL_CTRL_ENABLED
#if AP_DDS_GLOBAL_POS_CTRL_ENABLED
    // incoming REP147 goal interface global position
    static ardupilot_msgs_msg_GlobalPosition rx_global_position_control_topic;
#endif // AP_DDS_GLOBAL_POS_CTRL_ENABLED
#if AP_DDS_DYNAMIC_TF_SUB_ENABLED
    // incoming transforms
    static tf2_msgs_msg_TFMessage rx_dynamic_transforms_topic;
#endif // AP_DDS_DYNAMIC_TF_SUB_ENABLED
#if AP_DDS_COMPANION_CONTROL_ENABLED
    // incoming companion heartbeat
    static ardupilot_msgs_msg_CompanionHeartbeat rx_companion_heartbeat_topic;
    // incoming trajectory setpoint
    static ardupilot_msgs_msg_TrajectorySetpoint rx_trajectory_topic;
    // incoming attitude setpoint
    static ardupilot_msgs_msg_AttitudeSetpoint rx_attitude_topic;
#endif // AP_DDS_COMPANION_CONTROL_ENABLED
    HAL_Semaphore csem;

#if AP_DDS_PARAMETER_SERVER_ENABLED
    static rcl_interfaces_srv_SetParameters_Request set_parameter_request;
    static rcl_interfaces_srv_SetParameters_Response set_parameter_response;
    static rcl_interfaces_srv_GetParameters_Request get_parameters_request;
    static rcl_interfaces_srv_GetParameters_Response get_parameters_response;
    // Vortex F-19 (R1): write one parameter for the companion. reason is
    // the text of the result
    static bool set_parameter(const rcl_interfaces_msg_Parameter &request, const char *&reason) WARN_IF_UNUSED;
#endif

    // Vortex F-19 (M-5): each of these has at most one text in 5 s
    enum class ServiceText : uint8_t {
        ARM = 0,
        MODE,
        TAKEOFF,
        CONTROL,
        COMMAND,
        SET_PARAMETERS,
        GET_PARAMETERS,
        TRANSFORM,
        REPLY_DELAYED,
        REPLY_DROPPED,
        COUNT,  // must be last
    };
    AP_DDS_Text_Limit service_text_limit[uint8_t(ServiceText::COUNT)];
    char service_text_count[10];
    const char *service_text_end(ServiceText service) WARN_IF_UNUSED;
    void reply_dropped_text();

    // connection parametrics
    bool status_ok{false};
    // Vortex: the main thread reads it for the log
    std::atomic<bool> connected{false};

    // the readers and the repliers of this session. A message for an entity
    // that this session did not make is from before a loss of the link
    AP_DDS_Entity_Gate reader_gate;
    AP_DDS_Entity_Gate replier_gate;

    // the counters of the log record DDSL
    AP_DDS_Link_Count link_count;
    //! @brief Reserve the place of a topic message in the output stream, and count a failure
    void prepare_topic(const uxrObjectId &dw_id, ucdrBuffer &ub, uint32_t topic_size);

    // the acknowledges of the reliable output stream
    AP_DDS_Stream_Watch stream_watch;
    //! @brief Ask the agent for an acknowledge if the output stream makes no progress
    void check_output_stream();

    // subscription callback function
    static void on_topic_trampoline(uxrSession* session, uxrObjectId object_id, uint16_t request_id, uxrStreamId stream_id, struct ucdrBuffer* ub, uint16_t length, void* args);
    void on_topic(uxrSession* session, uxrObjectId object_id, uint16_t request_id, uxrStreamId stream_id, struct ucdrBuffer* ub, uint16_t length);

    // service replier callback function
    static void on_request_trampoline(uxrSession* session, uxrObjectId object_id, uint16_t request_id, SampleIdentity* sample_id, ucdrBuffer* ub, uint16_t length, void* args);
    void on_request(uxrSession* session, uxrObjectId object_id, uint16_t request_id, SampleIdentity* sample_id, ucdrBuffer* ub, uint16_t length);

    // Telemetry and service replies share one output stream.  A reply that
    // finds the stream full of telemetry waiting to be acknowledged is kept
    // here and sent as soon as there is room, instead of being lost.
    struct PendingReply {
        bool waiting;
        uxrObjectId replier_id;
        SampleIdentity sample_id;
        uint16_t length;
        uint32_t queued_ms;
        uint8_t data[64];
    };
    PendingReply pending_replies[4];
    //! @brief Send a service reply, keeping it for later if the output stream is full
    void send_reply(uxrSession* uxr_session, uxrObjectId replier_id, SampleIdentity* sample_id, uint8_t* buffer, size_t length);
    //! @brief Send the service replies that were waiting for room in the output stream
    void send_pending_replies();

    // delivery control parameters
    uxrDeliveryControl delivery_control {
        .max_samples = UXR_MAX_SAMPLES_UNLIMITED,
        .max_elapsed_time = 0,
        .max_bytes_per_second = 0,
        .min_pace_period = 0
    };

    // functions for serial transport
    bool ddsSerialInit();
    static bool serial_transport_open(uxrCustomTransport* args);
    static bool serial_transport_close(uxrCustomTransport* transport);
    static size_t serial_transport_write(uxrCustomTransport* transport, const uint8_t* buf, size_t len, uint8_t* error);
    static size_t serial_transport_read(uxrCustomTransport* transport, uint8_t* buf, size_t len, int timeout, uint8_t* error);
    struct {
        AP_HAL::UARTDriver *port;
        uxrCustomTransport transport;
    } serial;

#if AP_DDS_UDP_ENABLED
    // functions for udp transport
    bool ddsUdpInit();
    static bool udp_transport_open(uxrCustomTransport* args);
    static bool udp_transport_close(uxrCustomTransport* transport);
    static size_t udp_transport_write(uxrCustomTransport* transport, const uint8_t* buf, size_t len, uint8_t* error);
    static size_t udp_transport_read(uxrCustomTransport* transport, uint8_t* buf, size_t len, int timeout, uint8_t* error);

    struct {
        AP_Int32 port;
        // UDP endpoint
        AP_Networking_IPV4 ip{AP_DDS_DEFAULT_UDP_IP_ADDR};
        // UDP Allocation
        uxrCustomTransport transport;
        SocketAPM *socket;
    } udp;
#endif
    // pointer to transport's communication structure
    uxrCommunication *comm{nullptr};

    // client key we present
    static constexpr uint32_t key = 0xAAAABBBB;


public:
    ~AP_DDS_Client();

    bool start(void);
    void main_loop(void);

    //! @brief Initialize the client's transport
    //! @return True on successful initialization, false on failure
    bool init_transport() WARN_IF_UNUSED;

    //! @brief Initialize the client's uxr session and IO stream(s)
    //! @return True on successful initialization, false on failure
    bool init_session() WARN_IF_UNUSED;

    //! @brief Set up the client's participants, data read/writes,
    //         publishers, subscribers
    //! @return True on successful creation, false on failure
    bool create() WARN_IF_UNUSED;

    //! @brief Update the internally stored DDS messages with latest data
    void update();

#if AP_DDS_COMPANION_CONTROL_ENABLED
    //! @brief Pass the watchdog parameters to external control, so that
    //! changes take effect without a reboot.  Called from the main thread,
    //! which keeps it working when the DDS link is down.
    void update_control_config();
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

#if HAL_LOGGING_ENABLED
    //! @brief Write the log record of the DDS link. Called from the main thread
    void write_link_log() const;
#endif // HAL_LOGGING_ENABLED

    //! @brief GCS message prefix
    static constexpr const char* msg_prefix = "DDS:";

    //! @brief Parameter storage
    static const struct AP_Param::GroupInfo var_info[];

    //! @brief ROS_DOMAIN_ID
    AP_Int32 domain_id;

    //! @brief Timeout in milliseconds when pinging the XRCE agent
    AP_Int32 ping_timeout_ms;

    //! @brief Maximum number of attempts to ping the XRCE agent before exiting
    AP_Int8 ping_max_retry;

#if AP_DDS_IMU_PUB_ENABLED
    //! @brief Period of the IMU topic
    AP_Int16 imu_period_ms;
#endif
#if AP_DDS_TIME_PUB_ENABLED
    //! @brief Period of the time topic
    AP_Int16 time_period_ms;
#endif
#if AP_DDS_CLOCK_PUB_ENABLED
    //! @brief Period of the clock topic
    AP_Int16 clock_period_ms;
#endif

#if AP_DDS_COMPANION_CONTROL_ENABLED
    //! @brief Option bits
    enum class Option : uint32_t {
        // Vortex F-19 (S-122): bit 0 was "Implicit authority". The mode is
        // the authority now, so the bit has no effect. Bit 1 was "Allow
        // parameter changes" and has no effect: the operator-only list
        // applies (S-121). Do not give these bits a new meaning.
        // Vortex F-19 (S-90): the airframe has no RC receiver by design.
        // The pre-arm check of the RC cut-off channel then passes
        NO_RC_BY_DESIGN = (1U << 2),
        // Vortex F-19 (decision Q-9): external odometry from the DDS
        // transform topic is used only with this bit
        EXTERNAL_ODOMETRY = (1U << 3),
    };
    AP_Int32 options;

    // Vortex F-19 (S-90): the DDS thread runs, so companion control is on
    bool thread_started = false;

    // Vortex: the number of this boot (AP_DDS_Boot_Id). start() sets it before
    // the thread runs, and nothing changes it later
    uint32_t boot_id = 0;
    static uint32_t make_boot_id();

    //! @brief Time without a streaming setpoint before the vehicle holds
    AP_Int16 setpoint_timeout_ms;

    //! @brief Time without a companion heartbeat before the loss action is taken
    AP_Int16 heartbeat_timeout_ms;

    //! @brief Action taken when the companion heartbeat is lost
    AP_Int8 loss_action;

    //! @brief Wait in s before the return with the loss action hold, 0 is off
    AP_Int16 loss_wait_s;

    //! @brief RC channel which locks the companion out when high
    AP_Int8 rc_cutoff_channel;

    //! @brief Bitmask of output channels the companion may drive
    AP_Int32 servo_mask;

    //! @brief Floor of a companion position target in m above home, negative disables
    AP_Float alt_min_m;

    //! @brief Companion interface version (S-120), read-only
    AP_Int16 interface_version;

    //! @brief Lease of an update install in s, 0 is off (S-150)
    AP_Int16 update_lock_s;
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

    //! @brief Enum used to mark a topic as a data reader or writer
    enum class Topic_rw : uint8_t {
        DataReader = 0,
        DataWriter = 1,
    };

    //! @brief Convenience grouping for a single "channel" of data
    struct Topic_table {
        const uint8_t topic_id;
        const uint8_t pub_id;
        const uint8_t sub_id;    // added sub_id fields to avoid confusion
        const uxrObjectId dw_id;
        const uxrObjectId dr_id; // added dr_id fields to avoid confusion
        const Topic_rw topic_rw;
        const char* topic_name;
        const char* type_name;
        const uxrQoS_t qos;
    };
    static const struct Topic_table topics[];

    //! @brief Enum used to mark a service as a requester or replier
    enum class Service_rr : uint8_t {
        Requester = 0,
        Replier = 1,
    };

    //! @brief Convenience grouping for a single "channel" of services
    struct Service_table {
        //! @brief Request ID for the service
        const uint8_t req_id;

        //! @brief Reply ID for the service
        const uint8_t rep_id;

        //! @brief Service is requester or replier
        const Service_rr service_rr;

        //! @brief Service name as it appears in ROS
        const char* service_name;

        //! @brief Service requester message type
        const char* request_type;

        //! @brief Service replier message type
        const char* reply_type;

        //! @brief Service requester topic name
        const char* request_topic_name;

        //! @brief Service replier topic name
        const char* reply_topic_name;

        //! @brief QoS for the service
        const uxrQoS_t qos;
    };
    static const struct Service_table services[];
};

#endif // AP_DDS_ENABLED


