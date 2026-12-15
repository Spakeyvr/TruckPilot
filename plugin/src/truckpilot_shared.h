// TruckPilot shared memory layout (plugin <-> app).
// Mirrored in C# at app/TruckPilot.Ipc/SharedLayout.cs. Keep both in sync and bump the
// layout version when you change anything.
#pragma once
#include <stdint.h>

#define TP_TELEMETRY_MAPPING_NAME "Local\\TruckPilot.Telemetry.v1"
#define TP_CONTROL_MAPPING_NAME   "Local\\TruckPilot.Control.v1"
// Added later as its own block, so an app and a plugin of different ages still work together for everything else.
#define TP_JOB_MAPPING_NAME       "Local\\TruckPilot.Job.v1"
#define TP_TRAILERS_MAPPING_NAME  "Local\\TruckPilot.Trailers.v1"

#define TP_TELEMETRY_MAGIC 0x4C545054u  // 'TPTL'
#define TP_CONTROL_MAGIC   0x54435054u  // 'TPCT'
#define TP_JOB_MAGIC       0x424A5054u  // 'TPJB'
#define TP_JOB_LAYOUT_VERSION 1u
#define TP_TRAILERS_MAGIC  0x52545054u  // 'TPTR'
#define TP_TRAILERS_LAYOUT_VERSION 1u
#define TP_MAX_TRAILERS 4
#define TP_MAX_TRAILER_WHEELS 16
#define TP_LAYOUT_VERSION  1u

// If the app's heartbeat stops changing for this long, the plugin zeroes all outputs.
#define TP_CONTROL_TIMEOUT_MS 250u

// Button bits in tp_control_t::buttons. Each maps to a semantical game mix of the same name.
enum tp_button_bits : uint32_t
{
	TP_BTN_LBLINKER     = 1u << 0,  // "lblinker"     left blinker (toggle press)
	TP_BTN_RBLINKER     = 1u << 1,  // "rblinker"     right blinker (toggle press)
	TP_BTN_CRUIECTRL    = 1u << 2,  // "cruiectrl"    cruise control on/off
	TP_BTN_CRUIECTRLINC = 1u << 3,  // "cruiectrlinc" cruise speed +
	TP_BTN_CRUIECTRLDEC = 1u << 4,  // "cruiectrldec" cruise speed -
	TP_BTN_CRUIECTRLRES = 1u << 5,  // "cruiectrlres" cruise resume
	TP_BTN_ACCMODE      = 1u << 6,  // "accmode"      adaptive cruise mode
	TP_BTN_LANEASSIST   = 1u << 7,  // "laneassist"   game's own lane keeping assist
	TP_BTN_HAZARD       = 1u << 8,  // "flasher4way"  hazard lights (toggle press)
};

#pragma pack(push, 1)

// Written by the plugin once per physics frame (at frame_end), read by the app.
// Seqlock: sequence is odd while the plugin is writing. The reader retries if it sees
// an odd value, or if the value changed while it was copying.
struct tp_telemetry_t
{
	uint32_t magic;
	uint32_t layout_version;
	volatile uint32_t sequence;
	uint32_t telemetry_game_version;  // SCS_MAKE_VERSION(major, minor) of the telemetry API game version

	uint64_t frame_counter;
	uint64_t render_time_us;
	uint64_t simulation_time_us;
	uint64_t paused_simulation_time_us;

	uint8_t paused;               // 1 = game paused / in menu (telemetry not running)
	uint8_t input_device_active;  // 1 = our semantical input device is active (game is reading it)
	uint8_t control_link_ok;      // 1 = app heartbeat is fresh and control is enabled
	uint8_t _pad0;

	// World placement (meters, game world coordinates). Heading/pitch/roll are in
	// SCS units, where 0.25 = 90 degrees.
	double pos_x, pos_y, pos_z;
	float heading, pitch, roll;

	float speed;                 // m/s, negative when reversing
	float lin_vel[3];            // local linear velocity, m/s
	float ang_vel[3];            // local angular velocity, rotations/s
	float lin_acc[3];            // local linear acceleration, m/s^2

	float input_steering, input_throttle, input_brake, input_clutch;          // what the input mixes produce
	float effective_steering, effective_throttle, effective_brake, effective_clutch; // what the truck actually uses

	float cruise_control;        // m/s, 0 = off
	float engine_rpm;
	int32_t gear;
	int32_t displayed_gear;

	uint8_t lblinker;            // blinker lever/state on
	uint8_t rblinker;
	uint8_t light_lblinker;      // blinker lamp currently lit
	uint8_t light_rblinker;
	uint8_t hazard_warning;
	uint8_t parking_brake;
	uint8_t motor_brake;
	uint8_t engine_enabled;

	float navigation_distance;   // m
	float navigation_time;       // s
	float navigation_speed_limit;// m/s, 0 = unknown
	float local_scale;

	// Values the plugin actually sent to the game this frame (after watchdog/clamp).
	float sent_steering, sent_aforward, sent_abackward;
	uint32_t sent_buttons;
};

// Written by the app, read by the plugin at the start of every input frame.
struct tp_control_t
{
	uint32_t magic;
	uint32_t layout_version;
	volatile uint32_t sequence;
	uint32_t heartbeat;          // app increments this every tick; if it stops changing the plugin zeroes outputs

	uint8_t enable;              // master switch: 0 = plugin sends neutral values
	uint8_t _pad0[3];

	float steering;              // -1..1, COUNTERCLOCKWISE positive (= left, same as telemetry). Added on top of the
	                             // player's wheel. The plugin negates it for the game's clockwise-positive mix.
	float aforward;              // semantical "aforward" (throttle), added to the player's pedal. 0..1
	float abackward;             // semantical "abackward" (brake), added to the player's pedal. 0..1
	uint32_t buttons;            // tp_button_bits, held while the bit is set
};

// Written by the plugin: the current job (from the game's configuration events) and the trailer's position.
// Same seqlock as the telemetry block.
struct tp_job_t
{
	uint32_t magic;
	uint32_t layout_version;
	volatile uint32_t sequence;
	uint32_t job_serial;            // changes every time the job configuration arrives (new job, job ended, load)
	uint8_t job_active;             // 1 = a job with a destination is running
	uint8_t special_job;            // special transport (no destination company)
	uint8_t trailer_connected;
	uint8_t _pad0;
	char destination_city_id[64];   // game ids, e.g. "berlin", "posped"; empty when unknown
	char destination_company_id[64];
	char source_city_id[64];
	char source_company_id[64];
	uint32_t planned_distance_km;
	double trailer_x, trailer_y, trailer_z;
	float trailer_heading, trailer_pitch, trailer_roll;
};
// One trailer of the chain (index 0 is hitched to the truck). Positions in the trailer's own space as the SDK gives
// them: x right, y up, z backward (meters, from the trailer's reference point).
struct tp_trailer_t
{
	uint8_t connected;
	uint8_t has_config;              // the game sent this trailer's configuration (it exists)
	uint8_t _pad[2];
	double x, y, z;                  // world placement of the trailer's reference point
	float heading, pitch, roll;
	float hook[3];                   // where it is hitched (kingpin or drawbar eye)
	uint32_t wheel_count;
	float wheels[TP_MAX_TRAILER_WHEELS][3];
	char body_type[32];              // e.g. "dryvan", "flatbed" (the SDK reports it for the first trailer only)
	char id[64];                     // trailer definition, e.g. "scs.box.curtain..."
};

// Written by the plugin: the trailers (their configuration and where they are). Same seqlock as the other blocks.
struct tp_trailers_t
{
	uint32_t magic;
	uint32_t layout_version;
	volatile uint32_t sequence;
	uint32_t config_serial;          // changes whenever a truck or trailer configuration arrives
	float truck_hook[3];             // the truck's fifth wheel, truck space (x right, y up, z backward)
	char chain_type[32];             // e.g. "single", "double", "b_double"
	tp_trailer_t trailers[TP_MAX_TRAILERS];
};
#pragma pack(pop)

static_assert(sizeof(tp_telemetry_t) == 216, "tp_telemetry_t layout changed: update C# mirror");
static_assert(sizeof(tp_control_t) == 36, "tp_control_t layout changed: update C# mirror");
static_assert(sizeof(tp_job_t) == 316, "tp_job_t layout changed: update C# mirror");
static_assert(sizeof(tp_trailer_t) == 344, "tp_trailer_t layout changed: update C# mirror");
static_assert(sizeof(tp_trailers_t) == 1436, "tp_trailers_t layout changed: update C# mirror");
