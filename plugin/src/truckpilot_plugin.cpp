// TruckPilot game plugin (Phase 0).
//
// Deliberately small and simple: a crash here takes the whole game down.
//  * Telemetry API: collects truck state, publishes it to shared memory once per frame.
//  * Input API: registers a *semantical* device whose inputs feed the game's own mixes
//    ("steering", "aforward", "abackward", blinkers, cruise...). The game ADDS these on top
//    of the player's wheel/pedals, so the player's controller stays bound and its FFB keeps
//    working.
//  * Watchdog: if the app stops sending heartbeats, every output goes back to neutral.

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stddef.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <atomic>

#include "scssdk_telemetry.h"
#include "scssdk_input.h"
#include "eurotrucks2/scssdk_eut2.h"
#include "eurotrucks2/scssdk_telemetry_eut2.h"
#include "eurotrucks2/scssdk_input_eut2.h"
#include "amtrucks/scssdk_ats.h"
#include "amtrucks/scssdk_telemetry_ats.h"
#include "amtrucks/scssdk_input_ats.h"
#include "common/scssdk_telemetry_common_channels.h"
#include "common/scssdk_telemetry_truck_common_channels.h"
#include "common/scssdk_telemetry_trailer_common_channels.h"
#include "common/scssdk_telemetry_common_configs.h"

#include "truckpilot_shared.h"

// ---------------------------------------------------------------------------------------------
// Logging (goes to the game's log: Documents\Euro Truck Simulator 2\game.log.txt)

static std::atomic<scs_log_t> g_game_log{nullptr};

static void tp_log(const scs_log_type_t type, const char *const fmt, ...)
{
	scs_log_t log = g_game_log.load(std::memory_order_acquire);
	if (!log) return;
	char text[600];
	int prefix = _snprintf_s(text, sizeof(text), _TRUNCATE, "[TruckPilot] ");
	if (prefix < 0) prefix = 0;
	va_list args;
	va_start(args, fmt);
	vsnprintf_s(text + prefix, sizeof(text) - prefix, _TRUNCATE, fmt, args);
	va_end(args);
	log(type, text);
}

// ---------------------------------------------------------------------------------------------
// Shared memory

struct mapping_t
{
	HANDLE handle = nullptr;
	void *view = nullptr;
};

static mapping_t g_telemetry_map;
static mapping_t g_control_map;
static mapping_t g_job_map;
static mapping_t g_trailers_map;
static tp_trailers_t *g_shared_trailers = nullptr;  // in shared memory (null if it could not be made)
static tp_job_t *g_shared_job = nullptr;          // in shared memory
static tp_telemetry_t *g_shared_telemetry = nullptr;  // in shared memory
static tp_control_t *g_shared_control = nullptr;      // in shared memory

static bool open_mapping(mapping_t &m, const char *name, DWORD size)
{
	// CreateFileMapping opens the existing object if the app created it first. That's fine.
	m.handle = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE | SEC_COMMIT, 0, size, name);
	if (!m.handle) {
		tp_log(SCS_LOG_TYPE_error, "CreateFileMapping(%s) failed: %08X", name, GetLastError());
		return false;
	}
	m.view = MapViewOfFile(m.handle, FILE_MAP_ALL_ACCESS, 0, 0, size);
	if (!m.view) {
		tp_log(SCS_LOG_TYPE_error, "MapViewOfFile(%s) failed: %08X", name, GetLastError());
		CloseHandle(m.handle);
		m.handle = nullptr;
		return false;
	}
	return true;
}

static void close_mapping(mapping_t &m)
{
	if (m.view) { UnmapViewOfFile(m.view); m.view = nullptr; }
	if (m.handle) { CloseHandle(m.handle); m.handle = nullptr; }
}

// Both APIs (telemetry and input) use the shared memory, and the game may initialize them in
// any order, so the mappings are reference counted.
static int g_shared_refcount = 0;

static bool shared_acquire()
{
	if (g_shared_refcount++ > 0) return true;
	if (!open_mapping(g_telemetry_map, TP_TELEMETRY_MAPPING_NAME, sizeof(tp_telemetry_t)) ||
	    !open_mapping(g_control_map, TP_CONTROL_MAPPING_NAME, sizeof(tp_control_t)) ||
	    !open_mapping(g_job_map, TP_JOB_MAPPING_NAME, sizeof(tp_job_t))) {
		close_mapping(g_telemetry_map);
		close_mapping(g_control_map);
		close_mapping(g_job_map);
		g_shared_refcount = 0;
		return false;
	}
	g_shared_telemetry = static_cast<tp_telemetry_t *>(g_telemetry_map.view);
	g_shared_control = static_cast<tp_control_t *>(g_control_map.view);
	g_shared_job = static_cast<tp_job_t *>(g_job_map.view);
	// Optional: without it everything else still works.
	if (open_mapping(g_trailers_map, TP_TRAILERS_MAPPING_NAME, sizeof(tp_trailers_t))) g_shared_trailers = static_cast<tp_trailers_t *>(g_trailers_map.view);
	return true;
}

static void publish_shutdown_state();

static void shared_release()
{
	if (g_shared_refcount <= 0) return;
	if (--g_shared_refcount > 0) return;
	publish_shutdown_state();
	g_shared_telemetry = nullptr;
	g_shared_control = nullptr;
	g_shared_job = nullptr;
	g_shared_trailers = nullptr;
	close_mapping(g_trailers_map);
	close_mapping(g_telemetry_map);
	close_mapping(g_control_map);
	close_mapping(g_job_map);
}

// ---------------------------------------------------------------------------------------------
// Telemetry collection. Channel callbacks write into this local staging copy; at frame_end
// it's published to shared memory under the seqlock so the app never sees a half-written frame.

static tp_telemetry_t g_staging = {};
static SRWLOCK g_sent_lock = SRWLOCK_INIT;
static uint8_t g_sent_input_active = 0;
static uint8_t g_sent_link_ok = 0;
static float g_sent_steering = 0.0f, g_sent_aforward = 0.0f, g_sent_abackward = 0.0f;
static uint32_t g_sent_buttons = 0;
static bool g_telemetry_initialized = false;
static bool g_input_api_initialized = false;

static void publish_staging()
{
	if (!g_shared_telemetry) return;
	AcquireSRWLockShared(&g_sent_lock);
	g_staging.input_device_active = g_sent_input_active;
	g_staging.control_link_ok = g_sent_link_ok;
	g_staging.sent_steering = g_sent_steering;
	g_staging.sent_aforward = g_sent_aforward;
	g_staging.sent_abackward = g_sent_abackward;
	g_staging.sent_buttons = g_sent_buttons;
	ReleaseSRWLockShared(&g_sent_lock);
	tp_telemetry_t *dst = g_shared_telemetry;
	// Everything after the header (magic, version, sequence) is copied, so the sequence
	// field itself is never overwritten mid-copy.
	const size_t body = offsetof(tp_telemetry_t, telemetry_game_version);
	uint32_t seq = dst->sequence;
	if (seq & 1u) ++seq;          // left odd by an earlier crash/unload: recover
	dst->sequence = seq + 1u;     // odd: writing
	MemoryBarrier();
	dst->magic = TP_TELEMETRY_MAGIC;
	dst->layout_version = TP_LAYOUT_VERSION;
	memcpy(reinterpret_cast<char *>(dst) + body, reinterpret_cast<const char *>(&g_staging) + body, sizeof(tp_telemetry_t) - body);
	MemoryBarrier();
	dst->sequence = seq + 2u;     // even: done
}

static tp_job_t g_job_staging = {};

static void publish_job()
{
	if (!g_shared_job) return;
	tp_job_t *dst = g_shared_job;
	const size_t body = offsetof(tp_job_t, job_serial);
	uint32_t seq = dst->sequence;
	if (seq & 1u) ++seq;
	dst->sequence = seq + 1u;
	MemoryBarrier();
	dst->magic = TP_JOB_MAGIC;
	dst->layout_version = TP_JOB_LAYOUT_VERSION;
	memcpy(reinterpret_cast<char *>(dst) + body, reinterpret_cast<const char *>(&g_job_staging) + body, sizeof(tp_job_t) - body);
	MemoryBarrier();
	dst->sequence = seq + 2u;
}

static tp_trailers_t g_trailers_staging = {};

static void publish_trailers()
{
	if (!g_shared_trailers) return;
	tp_trailers_t *dst = g_shared_trailers;
	const size_t body = offsetof(tp_trailers_t, config_serial);
	uint32_t seq = dst->sequence;
	if (seq & 1u) ++seq;
	dst->sequence = seq + 1u;
	MemoryBarrier();
	dst->magic = TP_TRAILERS_MAGIC;
	dst->layout_version = TP_TRAILERS_LAYOUT_VERSION;
	memcpy(reinterpret_cast<char *>(dst) + body, reinterpret_cast<const char *>(&g_trailers_staging) + body, sizeof(tp_trailers_t) - body);
	MemoryBarrier();
	dst->sequence = seq + 2u;
}

static void publish_shutdown_state()
{
	if (g_shared_telemetry) {
		AcquireSRWLockExclusive(&g_sent_lock);
		g_sent_input_active = 0;
		g_sent_link_ok = 0;
		g_sent_steering = g_sent_aforward = g_sent_abackward = 0.0f;
		g_sent_buttons = 0;
		ReleaseSRWLockExclusive(&g_sent_lock);
		g_staging.paused = 1;
		publish_staging();
	}
	if (g_shared_job) {
		g_job_staging.job_active = 0;
		g_job_staging.trailer_connected = 0;
		++g_job_staging.job_serial;
		publish_job();
	}
	if (g_shared_trailers) {
		for (int n = 0; n < TP_MAX_TRAILERS; ++n) g_trailers_staging.trailers[n].connected = 0;
		++g_trailers_staging.config_serial;
		publish_trailers();
	}
}

#define UNUSED(x)

static SCSAPI_VOID store_float(const scs_string_t UNUSED(name), const scs_u32_t UNUSED(index), const scs_value_t *const value, const scs_context_t context)
{
	*static_cast<float *>(context) = (value && value->type == SCS_VALUE_TYPE_float) ? value->value_float.value : 0.0f;
}

static SCSAPI_VOID store_s32(const scs_string_t UNUSED(name), const scs_u32_t UNUSED(index), const scs_value_t *const value, const scs_context_t context)
{
	*static_cast<int32_t *>(context) = (value && value->type == SCS_VALUE_TYPE_s32) ? value->value_s32.value : 0;
}

static SCSAPI_VOID store_bool(const scs_string_t UNUSED(name), const scs_u32_t UNUSED(index), const scs_value_t *const value, const scs_context_t context)
{
	*static_cast<uint8_t *>(context) = (value && value->type == SCS_VALUE_TYPE_bool) ? (value->value_bool.value ? 1 : 0) : 0;
}

static SCSAPI_VOID store_fvector(const scs_string_t UNUSED(name), const scs_u32_t UNUSED(index), const scs_value_t *const value, const scs_context_t context)
{
	float *v = static_cast<float *>(context);
	if (value && value->type == SCS_VALUE_TYPE_fvector) {
		v[0] = value->value_fvector.x; v[1] = value->value_fvector.y; v[2] = value->value_fvector.z;
	} else {
		v[0] = v[1] = v[2] = 0.0f;
	}
}

static SCSAPI_VOID store_placement(const scs_string_t UNUSED(name), const scs_u32_t UNUSED(index), const scs_value_t *const value, const scs_context_t UNUSED(context))
{
	if (value && value->type == SCS_VALUE_TYPE_dplacement) {
		const scs_value_dplacement_t &p = value->value_dplacement;
		g_staging.pos_x = p.position.x; g_staging.pos_y = p.position.y; g_staging.pos_z = p.position.z;
		g_staging.heading = p.orientation.heading; g_staging.pitch = p.orientation.pitch; g_staging.roll = p.orientation.roll;
	} else {
		g_staging.pos_x = g_staging.pos_y = g_staging.pos_z = 0.0;
		g_staging.heading = g_staging.pitch = g_staging.roll = 0.0f;
	}
}

static SCSAPI_VOID store_trailer_placement(const scs_string_t UNUSED(name), const scs_u32_t UNUSED(index), const scs_value_t *const value, const scs_context_t UNUSED(context))
{
	if (value && value->type == SCS_VALUE_TYPE_dplacement) {
		const scs_value_dplacement_t &p = value->value_dplacement;
		g_job_staging.trailer_x = p.position.x; g_job_staging.trailer_y = p.position.y; g_job_staging.trailer_z = p.position.z;
		g_job_staging.trailer_heading = p.orientation.heading; g_job_staging.trailer_pitch = p.orientation.pitch; g_job_staging.trailer_roll = p.orientation.roll;
	} else {
		g_job_staging.trailer_x = g_job_staging.trailer_y = g_job_staging.trailer_z = 0.0;
		g_job_staging.trailer_heading = g_job_staging.trailer_pitch = g_job_staging.trailer_roll = 0.0f;
	}
}

static SCSAPI_VOID store_trailer_n_placement(const scs_string_t UNUSED(name), const scs_u32_t UNUSED(index), const scs_value_t *const value, const scs_context_t context)
{
	tp_trailer_t *t = static_cast<tp_trailer_t *>(context);
	if (value && value->type == SCS_VALUE_TYPE_dplacement) {
		const scs_value_dplacement_t &p = value->value_dplacement;
		t->x = p.position.x; t->y = p.position.y; t->z = p.position.z;
		t->heading = p.orientation.heading; t->pitch = p.orientation.pitch; t->roll = p.orientation.roll;
	} else {
		t->x = t->y = t->z = 0.0;
		t->heading = t->pitch = t->roll = 0.0f;
	}
}

template <size_t N>
static void copy_id(char (&dst)[N], const scs_value_t &v)
{
	dst[0] = 0;
	if (v.type == SCS_VALUE_TYPE_string && v.value_string.value) strncpy_s(dst, N, v.value_string.value, _TRUNCATE);
}

static void copy_fvector(float *dst, const scs_value_t &v)
{
	if (v.type == SCS_VALUE_TYPE_fvector) { dst[0] = v.value_fvector.x; dst[1] = v.value_fvector.y; dst[2] = v.value_fvector.z; }
}

// Truck and trailer configurations: where the hitches are, the trailer's wheels and body type.
static void on_vehicle_configuration(const scs_telemetry_configuration_t *info)
{
	if (strcmp(info->id, SCS_TELEMETRY_CONFIG_truck) == 0) {
		g_trailers_staging.truck_hook[0] = g_trailers_staging.truck_hook[1] = g_trailers_staging.truck_hook[2] = 0.0f;
		for (const scs_named_value_t *a = info->attributes; a && a->name; ++a)
			if (strcmp(a->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_hook_position) == 0) copy_fvector(g_trailers_staging.truck_hook, a->value);
		++g_trailers_staging.config_serial;
		publish_trailers();
		return;
	}
	// "trailer" (the old name for the first one) or "trailer.N"
	const size_t prefix = strlen(SCS_TELEMETRY_CONFIG_trailer);
	if (strncmp(info->id, SCS_TELEMETRY_CONFIG_trailer, prefix) != 0) return;
	int n = 0;
	if (info->id[prefix] == '.') {
		const char *num = info->id + prefix + 1;
		if (*num < '0' || *num > '9') return;
		char *end = nullptr;
		long parsed = strtol(num, &end, 10);
		if (!end || *end != 0 || parsed < 0 || parsed >= TP_MAX_TRAILERS) return;
		n = static_cast<int>(parsed);
	}
	else if (info->id[prefix] != 0) return;
	if (n < 0 || n >= TP_MAX_TRAILERS) return;
	tp_trailer_t &t = g_trailers_staging.trailers[n];
	t.has_config = 0;
	t.hook[0] = t.hook[1] = t.hook[2] = 0.0f;
	t.wheel_count = 0;
	memset(t.wheels, 0, sizeof(t.wheels));
	t.body_type[0] = t.id[0] = 0;
	if (n == 0) g_trailers_staging.chain_type[0] = 0;
	for (const scs_named_value_t *a = info->attributes; a && a->name; ++a) {
		t.has_config = 1;
		if (strcmp(a->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_hook_position) == 0) copy_fvector(t.hook, a->value);
		else if (strcmp(a->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_count) == 0 && a->value.type == SCS_VALUE_TYPE_u32) t.wheel_count = a->value.value_u32.value;
		else if (strcmp(a->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_position) == 0 && a->index != SCS_U32_NIL && a->index < TP_MAX_TRAILER_WHEELS) copy_fvector(t.wheels[a->index], a->value);
		else if (strcmp(a->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_body_type) == 0) copy_id(t.body_type, a->value);
		else if (strcmp(a->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_id) == 0) copy_id(t.id, a->value);
		else if (strcmp(a->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_chain_type) == 0 && n == 0) copy_id(g_trailers_staging.chain_type, a->value);
	}
	if (t.wheel_count > TP_MAX_TRAILER_WHEELS) t.wheel_count = TP_MAX_TRAILER_WHEELS;
	++g_trailers_staging.config_serial;
	if (t.has_config)
		tp_log(SCS_LOG_TYPE_message, "Trailer %d: %s, body %s, %u wheels, hook z %.2f", n, t.id, t.body_type, t.wheel_count, t.hook[2]);
	publish_trailers();
}

// The job configuration: sent when a job starts, when it ends (no attributes) and after loading a game.
static SCSAPI_VOID on_configuration(const scs_event_t UNUSED(event), const void *const event_info, const scs_context_t UNUSED(context))
{
	const scs_telemetry_configuration_t *info = static_cast<const scs_telemetry_configuration_t *>(event_info);
	if (!info || !info->id) return;
	if (strcmp(info->id, SCS_TELEMETRY_CONFIG_job) != 0) { on_vehicle_configuration(info); return; }
	g_job_staging.destination_city_id[0] = g_job_staging.destination_company_id[0] = 0;
	g_job_staging.source_city_id[0] = g_job_staging.source_company_id[0] = 0;
	g_job_staging.special_job = 0;
	g_job_staging.planned_distance_km = 0;
	for (const scs_named_value_t *a = info->attributes; a && a->name; ++a) {
		if (strcmp(a->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_destination_city_id) == 0) copy_id(g_job_staging.destination_city_id, a->value);
		else if (strcmp(a->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_destination_company_id) == 0) copy_id(g_job_staging.destination_company_id, a->value);
		else if (strcmp(a->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_source_city_id) == 0) copy_id(g_job_staging.source_city_id, a->value);
		else if (strcmp(a->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_source_company_id) == 0) copy_id(g_job_staging.source_company_id, a->value);
		else if (strcmp(a->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_special_job) == 0 && a->value.type == SCS_VALUE_TYPE_bool) g_job_staging.special_job = a->value.value_bool.value ? 1 : 0;
		else if (strcmp(a->name, SCS_TELEMETRY_CONFIG_ATTRIBUTE_planned_distance_km) == 0 && a->value.type == SCS_VALUE_TYPE_u32) g_job_staging.planned_distance_km = a->value.value_u32.value;
	}
	g_job_staging.job_active = g_job_staging.destination_city_id[0] ? 1 : 0;
	++g_job_staging.job_serial;
	tp_log(SCS_LOG_TYPE_message, "Job: %s / %s -> %s / %s", g_job_staging.source_company_id, g_job_staging.source_city_id,
		g_job_staging.destination_company_id, g_job_staging.destination_city_id);
	publish_job();
}

// A delivered or cancelled job ends the route even before the next configuration event.
static SCSAPI_VOID on_gameplay(const scs_event_t UNUSED(event), const void *const event_info, const scs_context_t UNUSED(context))
{
	const scs_telemetry_gameplay_event_t *info = static_cast<const scs_telemetry_gameplay_event_t *>(event_info);
	if (!info || !info->id) return;
	if (strcmp(info->id, SCS_TELEMETRY_GAMEPLAY_EVENT_job_delivered) == 0 || strcmp(info->id, SCS_TELEMETRY_GAMEPLAY_EVENT_job_cancelled) == 0) {
		g_job_staging.job_active = 0;
		++g_job_staging.job_serial;
		publish_job();
	}
}

static SCSAPI_VOID on_frame_start(const scs_event_t UNUSED(event), const void *const event_info, const scs_context_t UNUSED(context))
{
	const scs_telemetry_frame_start_t *info = static_cast<const scs_telemetry_frame_start_t *>(event_info);
	g_staging.render_time_us = info->render_time;
	g_staging.simulation_time_us = info->simulation_time;
	g_staging.paused_simulation_time_us = info->paused_simulation_time;
}

static SCSAPI_VOID on_frame_end(const scs_event_t UNUSED(event), const void *const UNUSED(event_info), const scs_context_t UNUSED(context))
{
	++g_staging.frame_counter;
	publish_staging();
	publish_job();
	publish_trailers();
}

static SCSAPI_VOID on_pause(const scs_event_t event, const void *const UNUSED(event_info), const scs_context_t UNUSED(context))
{
	g_staging.paused = (event == SCS_TELEMETRY_EVENT_paused) ? 1 : 0;
	publish_staging();  // frame_end doesn't fire while paused, so publish immediately
}

SCSAPI_RESULT scs_telemetry_init(const scs_u32_t version, const scs_telemetry_init_params_t *const params)
{
	if (version != SCS_TELEMETRY_VERSION_1_00) return SCS_RESULT_unsupported;
	const scs_telemetry_init_params_v100_t *p = static_cast<const scs_telemetry_init_params_v100_t *>(params);
	g_game_log.store(p->common.log, std::memory_order_release);

	const bool is_ets2 = strcmp(p->common.game_id, SCS_GAME_ID_EUT2) == 0;
	const bool is_ats = strcmp(p->common.game_id, SCS_GAME_ID_ATS) == 0;
	tp_log(SCS_LOG_TYPE_message, "Telemetry init: game '%s' telemetry version %u.%u",
		p->common.game_id, SCS_GET_MAJOR_VERSION(p->common.game_version), SCS_GET_MINOR_VERSION(p->common.game_version));
	if (!is_ets2 && !is_ats) {
		tp_log(SCS_LOG_TYPE_warning, "Unknown game, not loading");
		return SCS_RESULT_unsupported;
	}
	const scs_u32_t expected_ver = is_ets2 ? SCS_TELEMETRY_EUT2_GAME_VERSION_CURRENT : SCS_TELEMETRY_ATS_GAME_VERSION_CURRENT;
	if (SCS_GET_MAJOR_VERSION(p->common.game_version) > SCS_GET_MAJOR_VERSION(expected_ver)) {
		tp_log(SCS_LOG_TYPE_warning, "Game telemetry major version is newer than this plugin was built for");
	}

	if (!shared_acquire()) return SCS_RESULT_generic_error;

	memset(&g_staging, 0, sizeof(g_staging));
	memset(&g_job_staging, 0, sizeof(g_job_staging));
	memset(&g_trailers_staging, 0, sizeof(g_trailers_staging));
	g_job_staging.magic = TP_JOB_MAGIC;
	g_job_staging.layout_version = TP_JOB_LAYOUT_VERSION;
	g_staging.magic = TP_TELEMETRY_MAGIC;
	g_staging.layout_version = TP_LAYOUT_VERSION;
	g_staging.telemetry_game_version = p->common.game_version;
	g_staging.paused = 1;

	const bool events_ok =
		p->register_for_event(SCS_TELEMETRY_EVENT_frame_start, on_frame_start, nullptr) == SCS_RESULT_ok &&
		p->register_for_event(SCS_TELEMETRY_EVENT_frame_end, on_frame_end, nullptr) == SCS_RESULT_ok &&
		p->register_for_event(SCS_TELEMETRY_EVENT_paused, on_pause, nullptr) == SCS_RESULT_ok &&
		p->register_for_event(SCS_TELEMETRY_EVENT_started, on_pause, nullptr) == SCS_RESULT_ok &&
		p->register_for_event(SCS_TELEMETRY_EVENT_configuration, on_configuration, nullptr) == SCS_RESULT_ok;
	if (!events_ok) {
		tp_log(SCS_LOG_TYPE_error, "Unable to register telemetry events");
		shared_release();
		return SCS_RESULT_generic_error;
	}
	// Gameplay events exist since telemetry 1.01 of the game; optional.
	if (p->register_for_event(SCS_TELEMETRY_EVENT_gameplay, on_gameplay, nullptr) != SCS_RESULT_ok)
		tp_log(SCS_LOG_TYPE_warning, "Gameplay events not available");

	// Missing channels are OK: they just stay at zero (we log which ones fail).
	int failed = 0;
#define REG(channel, type, store, field) \
	if (p->register_for_channel(channel, SCS_U32_NIL, SCS_VALUE_TYPE_##type, SCS_TELEMETRY_CHANNEL_FLAG_no_value, store, field) != SCS_RESULT_ok) { \
		tp_log(SCS_LOG_TYPE_warning, "Channel not available: %s", channel); ++failed; }

	REG(SCS_TELEMETRY_TRUCK_CHANNEL_world_placement,         dplacement, store_placement, nullptr);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_speed,                   float,   store_float,   &g_staging.speed);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_local_linear_velocity,   fvector, store_fvector, g_staging.lin_vel);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_local_angular_velocity,  fvector, store_fvector, g_staging.ang_vel);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_local_linear_acceleration, fvector, store_fvector, g_staging.lin_acc);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_input_steering,          float,   store_float,   &g_staging.input_steering);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_input_throttle,          float,   store_float,   &g_staging.input_throttle);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_input_brake,             float,   store_float,   &g_staging.input_brake);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_input_clutch,            float,   store_float,   &g_staging.input_clutch);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_effective_steering,      float,   store_float,   &g_staging.effective_steering);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_effective_throttle,      float,   store_float,   &g_staging.effective_throttle);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_effective_brake,         float,   store_float,   &g_staging.effective_brake);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_effective_clutch,        float,   store_float,   &g_staging.effective_clutch);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_cruise_control,          float,   store_float,   &g_staging.cruise_control);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_engine_rpm,              float,   store_float,   &g_staging.engine_rpm);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_engine_gear,             s32,     store_s32,     &g_staging.gear);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_displayed_gear,          s32,     store_s32,     &g_staging.displayed_gear);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_lblinker,                bool,    store_bool,    &g_staging.lblinker);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_rblinker,                bool,    store_bool,    &g_staging.rblinker);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_light_lblinker,          bool,    store_bool,    &g_staging.light_lblinker);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_light_rblinker,          bool,    store_bool,    &g_staging.light_rblinker);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_hazard_warning,          bool,    store_bool,    &g_staging.hazard_warning);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_parking_brake,           bool,    store_bool,    &g_staging.parking_brake);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_motor_brake,             bool,    store_bool,    &g_staging.motor_brake);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_engine_enabled,          bool,    store_bool,    &g_staging.engine_enabled);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_navigation_distance,     float,   store_float,   &g_staging.navigation_distance);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_navigation_time,         float,   store_float,   &g_staging.navigation_time);
	REG(SCS_TELEMETRY_TRUCK_CHANNEL_navigation_speed_limit,  float,   store_float,   &g_staging.navigation_speed_limit);
	REG(SCS_TELEMETRY_CHANNEL_local_scale,                   float,   store_float,   &g_staging.local_scale);
	REG(SCS_TELEMETRY_TRAILER_CHANNEL_connected,             bool,    store_bool,    &g_job_staging.trailer_connected);
	REG(SCS_TELEMETRY_TRAILER_CHANNEL_world_placement,       dplacement, store_trailer_placement, nullptr);
	for (int n = 0; n < TP_MAX_TRAILERS; ++n) {
		char channel[64];
		_snprintf_s(channel, sizeof(channel), _TRUNCATE, "trailer.%d.connected", n);
		if (p->register_for_channel(channel, SCS_U32_NIL, SCS_VALUE_TYPE_bool, SCS_TELEMETRY_CHANNEL_FLAG_no_value, store_bool, &g_trailers_staging.trailers[n].connected) != SCS_RESULT_ok) ++failed;
		_snprintf_s(channel, sizeof(channel), _TRUNCATE, "trailer.%d.world.placement", n);
		if (p->register_for_channel(channel, SCS_U32_NIL, SCS_VALUE_TYPE_dplacement, SCS_TELEMETRY_CHANNEL_FLAG_no_value, store_trailer_n_placement, &g_trailers_staging.trailers[n]) != SCS_RESULT_ok) ++failed;
	}
#undef REG

	g_telemetry_initialized = true;
	publish_staging();
	publish_job();
	publish_trailers();
	tp_log(SCS_LOG_TYPE_message, "Telemetry ready (%d channel(s) unavailable)", failed);
	return SCS_RESULT_ok;
}

SCSAPI_VOID scs_telemetry_shutdown(void)
{
	if (g_telemetry_initialized) {
		g_staging.paused = 1;
		publish_staging();
		g_job_staging.job_active = 0;
		g_job_staging.trailer_connected = 0;
		++g_job_staging.job_serial;
		publish_job();
		for (int n = 0; n < TP_MAX_TRAILERS; ++n) g_trailers_staging.trailers[n].connected = 0;
		++g_trailers_staging.config_serial;
		publish_trailers();
		g_telemetry_initialized = false;
		shared_release();
	}
	tp_log(SCS_LOG_TYPE_message, "Telemetry shutdown");
	if (!g_input_api_initialized) g_game_log.store(nullptr, std::memory_order_release);  // input API may still be using the log
}

// ---------------------------------------------------------------------------------------------
// Semantical input device

// Order matters: indices are used below. Names must match the game's mix names (controls.sii).
enum input_index_t : scs_u32_t
{
	IN_STEERING = 0,
	IN_AFORWARD,
	IN_ABACKWARD,
	IN_LBLINKER,
	IN_RBLINKER,
	IN_CRUIECTRL,
	IN_CRUIECTRLINC,
	IN_CRUIECTRLDEC,
	IN_CRUIECTRLRES,
	IN_ACCMODE,
	IN_LANEASSIST,
	IN_HAZARD,
	IN_COUNT
};

static const scs_input_device_input_t g_inputs[IN_COUNT] = {
	{"steering",     "Steering",           SCS_VALUE_TYPE_float},
	{"aforward",     "Throttle",           SCS_VALUE_TYPE_float},
	{"abackward",    "Brake",              SCS_VALUE_TYPE_float},
	{"lblinker",     "Left blinker",       SCS_VALUE_TYPE_bool},
	{"rblinker",     "Right blinker",      SCS_VALUE_TYPE_bool},
	{"cruiectrl",    "Cruise control",     SCS_VALUE_TYPE_bool},
	{"cruiectrlinc", "Cruise speed up",    SCS_VALUE_TYPE_bool},
	{"cruiectrldec", "Cruise speed down",  SCS_VALUE_TYPE_bool},
	{"cruiectrlres", "Cruise resume",      SCS_VALUE_TYPE_bool},
	{"accmode",      "Adaptive cruise",    SCS_VALUE_TYPE_bool},
	{"laneassist",   "Lane assist",        SCS_VALUE_TYPE_bool},
	{"flasher4way",  "Hazard lights",      SCS_VALUE_TYPE_bool},
};

static const uint32_t g_button_bit_for_input[IN_COUNT] = {
	0, 0, 0,
	TP_BTN_LBLINKER, TP_BTN_RBLINKER,
	TP_BTN_CRUIECTRL, TP_BTN_CRUIECTRLINC, TP_BTN_CRUIECTRLDEC, TP_BTN_CRUIECTRLRES,
	TP_BTN_ACCMODE, TP_BTN_LANEASSIST, TP_BTN_HAZARD,
};

struct input_state_t
{
	bool initialized = false;
	bool last_enable = false;
	uint32_t last_heartbeat = 0;
	ULONGLONG last_heartbeat_change_ms = 0;
	float steering = 0.0f, aforward = 0.0f, abackward = 0.0f;
	uint32_t buttons = 0;
	scs_u32_t next_input = 0;
};
static input_state_t g_input;

static float clampf(float v, float lo, float hi)
{
	if (!isfinite(v)) return 0.0f;  // NaN / Inf -> neutral
	return v < lo ? lo : (v > hi ? hi : v);
}

// Reads the app's control block (seqlock) and applies the watchdog. Called once per input frame.
static void refresh_control()
{
	tp_control_t c = {};
	bool got = false;
	if (g_shared_control) {
		for (int attempt = 0; attempt < 16 && !got; ++attempt) {
			const uint32_t s1 = g_shared_control->sequence;
			if (s1 & 1u) { YieldProcessor(); continue; }
			MemoryBarrier();
			memcpy(&c, (const void *)g_shared_control, sizeof(c));
			MemoryBarrier();
			got = (g_shared_control->sequence == s1);
			if (!got) YieldProcessor();
		}
	}

	const ULONGLONG now = GetTickCount64();
	bool link_ok = false;
	if (got) {
		if (c.magic == TP_CONTROL_MAGIC && c.layout_version == TP_LAYOUT_VERSION) {
			if (c.heartbeat != g_input.last_heartbeat) {
				g_input.last_heartbeat = c.heartbeat;
				g_input.last_heartbeat_change_ms = now;
			}
			const bool fresh = g_input.last_heartbeat_change_ms != 0 && (now - g_input.last_heartbeat_change_ms) <= TP_CONTROL_TIMEOUT_MS;
			g_input.last_enable = (c.enable != 0);
			if (fresh && c.enable) {
				link_ok = true;
				g_input.steering = clampf(c.steering, -1.0f, 1.0f);
				g_input.aforward = clampf(c.aforward, 0.0f, 1.0f);
				g_input.abackward = clampf(c.abackward, 0.0f, 1.0f);
				g_input.buttons = c.buttons;
			} else {
				g_input.steering = g_input.aforward = g_input.abackward = 0.0f;
				g_input.buttons = 0;
			}
		} else {
			g_input.last_enable = false;
			g_input.steering = g_input.aforward = g_input.abackward = 0.0f;
			g_input.buttons = 0;
		}
	} else {
		// Seqlock contention on this frame: hold previous output while the heartbeat is still fresh
		// instead of dropping steering/pedals to zero for a frame.
		const bool fresh = g_input.last_heartbeat_change_ms != 0 && (now - g_input.last_heartbeat_change_ms) <= TP_CONTROL_TIMEOUT_MS;
		if (fresh) {
			link_ok = g_input.last_enable;
		} else {
			g_input.last_enable = false;
			g_input.steering = g_input.aforward = g_input.abackward = 0.0f;
			g_input.buttons = 0;
		}
	}

	AcquireSRWLockExclusive(&g_sent_lock);
	g_sent_link_ok = link_ok ? 1 : 0;
	g_sent_steering = g_input.steering;
	g_sent_aforward = g_input.aforward;
	g_sent_abackward = g_input.abackward;
	g_sent_buttons = g_input.buttons;
	ReleaseSRWLockExclusive(&g_sent_lock);
}

static SCSAPI_VOID input_active_callback(const scs_u8_t active, const scs_context_t UNUSED(context))
{
	AcquireSRWLockExclusive(&g_sent_lock);
	g_sent_input_active = active ? 1 : 0;
	ReleaseSRWLockExclusive(&g_sent_lock);
	tp_log(SCS_LOG_TYPE_message, "Input device %s", active ? "active" : "inactive");
}

// The device has few inputs, so every input is reported every frame (as the SDK example does).
static SCSAPI_RESULT input_event_callback(scs_input_event_t *const event_info, const scs_u32_t flags, const scs_context_t UNUSED(context))
{
	if (flags & SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame) {
		refresh_control();
		g_input.next_input = 0;
	}
	if (g_input.next_input >= IN_COUNT) return SCS_RESULT_not_found;

	const scs_u32_t i = g_input.next_input++;
	event_info->input_index = i;
	switch (i) {
	// The game's semantical "steering" mix input is CLOCKWISE-positive (the mix subtracts it), while
	// telemetry steering is counterclockwise-positive. Measured in-game with the Phase 0 step test
	// (2026-11-25, ETS2 1.62): +0.10 sent -> effective steering -0.10. We negate here so the app
	// works in one convention (CCW positive, same as telemetry).
	case IN_STEERING:  event_info->value_float.value = -g_input.steering; break;
	case IN_AFORWARD:  event_info->value_float.value = g_input.aforward; break;
	case IN_ABACKWARD: event_info->value_float.value = g_input.abackward; break;
	default:           event_info->value_bool.value = (g_input.buttons & g_button_bit_for_input[i]) ? 1 : 0; break;
	}
	return SCS_RESULT_ok;
}

SCSAPI_RESULT scs_input_init(const scs_u32_t version, const scs_input_init_params_t *const params)
{
	if (version != SCS_INPUT_VERSION_1_00) return SCS_RESULT_unsupported;
	const scs_input_init_params_v100_t *p = static_cast<const scs_input_init_params_v100_t *>(params);
	if (!g_game_log.load(std::memory_order_acquire)) g_game_log.store(p->common.log, std::memory_order_release);

	if (strcmp(p->common.game_id, SCS_GAME_ID_EUT2) != 0 && strcmp(p->common.game_id, SCS_GAME_ID_ATS) != 0) {
		return SCS_RESULT_unsupported;
	}
	if (!shared_acquire()) return SCS_RESULT_generic_error;

	scs_input_device_t device = {};
	device.name = "truckpilot";
	device.display_name = "TruckPilot";
	device.type = SCS_INPUT_DEVICE_TYPE_semantical;
	device.input_count = IN_COUNT;
	device.inputs = g_inputs;
	device.callback_context = nullptr;
	device.input_active_callback = input_active_callback;
	device.input_event_callback = input_event_callback;

	if (p->register_device(&device) != SCS_RESULT_ok) {
		tp_log(SCS_LOG_TYPE_error, "Unable to register semantical input device");
		shared_release();
		return SCS_RESULT_generic_error;
	}
	g_input = input_state_t{};
	// Seed last_heartbeat from any pre-existing control block so stale data left by a crashed app is never applied on init.
	if (g_shared_control && g_shared_control->magic == TP_CONTROL_MAGIC && g_shared_control->layout_version == TP_LAYOUT_VERSION)
		g_input.last_heartbeat = g_shared_control->heartbeat;
	g_input.initialized = true;
	g_input_api_initialized = true;
	tp_log(SCS_LOG_TYPE_message, "Semantical input device registered (%u inputs)", (unsigned)IN_COUNT);
	return SCS_RESULT_ok;
}

SCSAPI_VOID scs_input_shutdown(void)
{
	if (g_input.initialized) {
		AcquireSRWLockExclusive(&g_sent_lock);
		g_sent_input_active = 0;
		g_sent_link_ok = 0;
		g_sent_steering = g_sent_aforward = g_sent_abackward = 0.0f;
		g_sent_buttons = 0;
		ReleaseSRWLockExclusive(&g_sent_lock);
		g_input.initialized = false;
		g_input_api_initialized = false;
		shared_release();
	}
	tp_log(SCS_LOG_TYPE_message, "Input shutdown");
	if (!g_telemetry_initialized) g_game_log.store(nullptr, std::memory_order_release);
}

BOOL APIENTRY DllMain(HMODULE UNUSED(module), DWORD UNUSED(reason), LPVOID UNUSED(reserved))
{
	return TRUE;
}
