// Fake game harness: loads truckpilot.dll like ETS2 does, drives the telemetry + input APIs,
// and checks the shared memory contract. Run: fake_game.exe <path to truckpilot.dll>
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <string>
#include <vector>

#include "scssdk_telemetry.h"
#include "scssdk_input.h"
#include "eurotrucks2/scssdk_eut2.h"
#include "eurotrucks2/scssdk_telemetry_eut2.h"
#include "eurotrucks2/scssdk_input_eut2.h"
#include "common/scssdk_telemetry_truck_common_channels.h"
#include "common/scssdk_telemetry_common_configs.h"
#include "truckpilot_shared.h"

static int g_failures = 0;
#define CHECK(cond, ...) do { if (cond) { printf("  ok   "); } else { printf("  FAIL "); ++g_failures; } printf(__VA_ARGS__); printf("\n"); } while (0)

struct channel_reg { std::string name; scs_value_type_t type; scs_telemetry_channel_callback_t cb; scs_context_t ctx; };
struct event_reg { scs_event_t ev; scs_telemetry_event_callback_t cb; scs_context_t ctx; };
static std::vector<channel_reg> g_channels;
static std::vector<event_reg> g_events;
static scs_input_device_t g_device = {};
static std::vector<scs_input_device_input_t> g_device_inputs;
static bool g_device_registered = false;

static SCSAPI_VOID fake_log(const scs_log_type_t type, const scs_string_t msg) { printf("    [game log %d] %s\n", (int)type, msg); }

static SCSAPI_RESULT fake_register_event(const scs_event_t ev, const scs_telemetry_event_callback_t cb, const scs_context_t ctx)
{ g_events.push_back({ev, cb, ctx}); return SCS_RESULT_ok; }
static SCSAPI_RESULT fake_unregister_event(const scs_event_t) { return SCS_RESULT_ok; }
static SCSAPI_RESULT fake_register_channel(const scs_string_t name, const scs_u32_t, const scs_value_type_t type, const scs_u32_t, const scs_telemetry_channel_callback_t cb, const scs_context_t ctx)
{ g_channels.push_back({name, type, cb, ctx}); return SCS_RESULT_ok; }
static SCSAPI_RESULT fake_unregister_channel(const scs_string_t, const scs_u32_t, const scs_value_type_t) { return SCS_RESULT_ok; }
static SCSAPI_RESULT fake_register_device(const scs_input_device_t *const d)
{
	g_device = *d;
	g_device_inputs.assign(d->inputs, d->inputs + d->input_count);
	g_device.inputs = g_device_inputs.data();
	g_device_registered = true;
	return SCS_RESULT_ok;
}

static void fire_event(scs_event_t ev, const void *info)
{ for (auto &e : g_events) if (e.ev == ev) e.cb(ev, info, e.ctx); }

static void push_channel(const char *name, const scs_value_t &v)
{ for (auto &c : g_channels) if (c.name == name) c.cb(name, SCS_U32_NIL, &v, c.ctx); }

static void sim_frame(double x, double z, float heading, float speed, float steer)
{
	scs_telemetry_frame_start_t fs = {};
	fs.render_time = 1000; fs.simulation_time = 1000; fs.paused_simulation_time = 1000;
	fire_event(SCS_TELEMETRY_EVENT_frame_start, &fs);
	scs_value_t v = {};
	v.type = SCS_VALUE_TYPE_dplacement;
	v.value_dplacement.position.x = x; v.value_dplacement.position.y = 12.5; v.value_dplacement.position.z = z;
	v.value_dplacement.orientation.heading = heading;
	push_channel(SCS_TELEMETRY_TRUCK_CHANNEL_world_placement, v);
	v = {}; v.type = SCS_VALUE_TYPE_float; v.value_float.value = speed;
	push_channel(SCS_TELEMETRY_TRUCK_CHANNEL_speed, v);
	v.value_float.value = steer;
	push_channel(SCS_TELEMETRY_TRUCK_CHANNEL_effective_steering, v);
	v = {}; v.type = SCS_VALUE_TYPE_bool; v.value_bool.value = 1;
	push_channel(SCS_TELEMETRY_TRUCK_CHANNEL_lblinker, v);
	fire_event(SCS_TELEMETRY_EVENT_frame_end, nullptr);
}

// Pulls one frame of input events. Returns values indexed by input.
static std::vector<float> poll_input()
{
	std::vector<float> out(g_device_inputs.size(), -999.0f);
	scs_u32_t flags = SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame;
	for (int guard = 0; guard < 1000; ++guard) {
		scs_input_event_t e = {};
		const scs_result_t r = g_device.input_event_callback(&e, flags, g_device.callback_context);
		flags = 0;
		if (r == SCS_RESULT_not_found) break;
		if (r != SCS_RESULT_ok || e.input_index >= out.size()) { out.assign(out.size(), -1000.0f); break; }
		out[e.input_index] = g_device_inputs[e.input_index].value_type == SCS_VALUE_TYPE_float ? e.value_float.value : (float)e.value_bool.value;
	}
	return out;
}

static bool read_trailers(tp_trailers_t &t)
{
	HANDLE h = OpenFileMappingA(FILE_MAP_READ, FALSE, TP_TRAILERS_MAPPING_NAME);
	if (!h) return false;
	void *p = MapViewOfFile(h, FILE_MAP_READ, 0, 0, sizeof(tp_trailers_t));
	bool ok = false;
	if (p) { memcpy(&t, p, sizeof(t)); ok = (t.sequence & 1u) == 0; UnmapViewOfFile(p); }
	CloseHandle(h);
	return ok;
}

static bool read_telemetry(tp_telemetry_t &t)
{
	HANDLE h = OpenFileMappingA(FILE_MAP_READ, FALSE, TP_TELEMETRY_MAPPING_NAME);
	if (!h) return false;
	void *p = MapViewOfFile(h, FILE_MAP_READ, 0, 0, sizeof(tp_telemetry_t));
	bool ok = false;
	if (p) {
		const tp_telemetry_t *s = static_cast<const tp_telemetry_t *>(p);
		for (int i = 0; i < 10 && !ok; ++i) {
			uint32_t s1 = s->sequence;
			if (s1 & 1) continue;
			memcpy(&t, p, sizeof(t));
			ok = (s->sequence == s1);
		}
		UnmapViewOfFile(p);
	}
	CloseHandle(h);
	return ok;
}

struct control_writer
{
	HANDLE h = nullptr; tp_control_t *c = nullptr; uint32_t hb = 0;
	bool open()
	{
		h = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, sizeof(tp_control_t), TP_CONTROL_MAPPING_NAME);
		if (!h) return false;
		c = static_cast<tp_control_t *>(MapViewOfFile(h, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(tp_control_t)));
		return c != nullptr;
	}
	void write(bool enable, float steer, float thr, float brk, uint32_t buttons, bool beat = true)
	{
		uint32_t seq = c->sequence & ~1u;
		c->sequence = seq + 1; MemoryBarrier();
		c->magic = TP_CONTROL_MAGIC; c->layout_version = TP_LAYOUT_VERSION;
		if (beat) c->heartbeat = ++hb;
		c->enable = enable ? 1 : 0; c->steering = steer; c->aforward = thr; c->abackward = brk; c->buttons = buttons;
		MemoryBarrier(); c->sequence = seq + 2;
	}
	void close() { if (c) UnmapViewOfFile(c); if (h) CloseHandle(h); c = nullptr; h = nullptr; }
};

typedef SCSAPI_RESULT_FPTR(tel_init_t)(const scs_u32_t, const scs_telemetry_init_params_t *const);
typedef SCSAPI_VOID_FPTR(shutdown_t)(void);
typedef SCSAPI_RESULT_FPTR(inp_init_t)(const scs_u32_t, const scs_input_init_params_t *const);

static int run_cycle(const char *dll_path, int cycle)
{
	printf("== load/init cycle %d\n", cycle);
	g_channels.clear(); g_events.clear(); g_device_registered = false;

	HMODULE m = LoadLibraryA(dll_path);
	CHECK(m != nullptr, "LoadLibrary");
	if (!m) return 1;
	auto tel_init = (tel_init_t)GetProcAddress(m, "scs_telemetry_init");
	auto tel_shutdown = (shutdown_t)GetProcAddress(m, "scs_telemetry_shutdown");
	auto inp_init = (inp_init_t)GetProcAddress(m, "scs_input_init");
	auto inp_shutdown = (shutdown_t)GetProcAddress(m, "scs_input_shutdown");
	CHECK(tel_init && tel_shutdown && inp_init && inp_shutdown, "all four SDK entry points exported");
	if (!(tel_init && tel_shutdown && inp_init && inp_shutdown)) return 1;

	// The game may start the app first: app creates the control mapping before the plugin loads.
	control_writer cw;
	CHECK(cw.open(), "control mapping created by 'app' before plugin init");

	scs_input_init_params_v100_t ip = {};
	ip.common.game_name = "Euro Truck Simulator 2"; ip.common.game_id = SCS_GAME_ID_EUT2;
	ip.common.game_version = SCS_INPUT_EUT2_GAME_VERSION_CURRENT; ip.common.log = fake_log;
	ip.register_device = fake_register_device;
	CHECK(inp_init(SCS_INPUT_VERSION_1_00, &ip) == SCS_RESULT_ok, "scs_input_init ok (input first)");
	CHECK(g_device_registered && g_device.type == SCS_INPUT_DEVICE_TYPE_semantical, "semantical device registered");
	CHECK(g_device_inputs.size() == 12 && strcmp(g_device_inputs[0].name, "steering") == 0 && strcmp(g_device_inputs[11].name, "flasher4way") == 0, "12 inputs, [0] = steering, [11] = flasher4way");

	scs_telemetry_init_params_v100_t tp = {};
	tp.common.game_name = "Euro Truck Simulator 2"; tp.common.game_id = SCS_GAME_ID_EUT2;
	tp.common.game_version = SCS_TELEMETRY_EUT2_GAME_VERSION_CURRENT; tp.common.log = fake_log;
	tp.register_for_event = fake_register_event; tp.unregister_from_event = fake_unregister_event;
	tp.register_for_channel = fake_register_channel; tp.unregister_from_channel = fake_unregister_channel;
	CHECK(tel_init(SCS_TELEMETRY_VERSION_1_00, &tp) == SCS_RESULT_ok, "scs_telemetry_init ok");
	CHECK(g_channels.size() >= 25, "registered %zu channels", g_channels.size());

	g_device.input_active_callback(1, g_device.callback_context);
	fire_event(SCS_TELEMETRY_EVENT_started, nullptr);

	// 1) control passes through
	cw.write(true, 0.25f, 0.5f, 0.0f, TP_BTN_LBLINKER | TP_BTN_ACCMODE);
	auto in = poll_input();
	CHECK(fabsf(in[0] + 0.25f) < 1e-6f, "steering 0.25 (CCW) delivered as -0.25 (game mix is CW) (got %.3f)", in[0]);
	CHECK(fabsf(in[1] - 0.5f) < 1e-6f, "throttle 0.5 delivered (got %.3f)", in[1]);
	CHECK(in[2] == 0.0f, "brake 0 delivered");
	CHECK(in[3] == 1.0f && in[4] == 0.0f, "left blinker pressed, right not");
	CHECK(in[9] == 1.0f && in[11] == 0.0f, "accmode pressed, hazard lights not");
	cw.write(true, 0.25f, 0.5f, 0.0f, TP_BTN_HAZARD);
	in = poll_input();
	CHECK(in[11] == 1.0f && in[3] == 0.0f && in[10] == 0.0f, "hazard lights pressed, nothing else");

	sim_frame(-31234.5, 18765.25, 0.25f, 22.2f, 0.1f);
	tp_telemetry_t t = {};
	CHECK(read_telemetry(t), "telemetry readable");
	CHECK(t.magic == TP_TELEMETRY_MAGIC && t.layout_version == TP_LAYOUT_VERSION, "telemetry magic/version");
	CHECK(t.frame_counter >= 1 && t.paused == 0, "frame counter %llu, not paused", (unsigned long long)t.frame_counter);
	CHECK(t.pos_x == -31234.5 && t.pos_z == 18765.25 && t.heading == 0.25f, "placement x/z/heading");
	CHECK(fabsf(t.speed - 22.2f) < 1e-5f && t.lblinker == 1, "speed + lblinker");
	CHECK(fabsf(t.sent_steering - 0.25f) < 1e-6f && t.control_link_ok == 1 && t.input_device_active == 1, "sent_steering/link/device reported");
	CHECK((t.sequence & 1u) == 0, "sequence even after publish");

	// 1b) truck and trailer configuration, trailer placement
	{
		scs_named_value_t truck_attrs[2] = {};
		truck_attrs[0].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_hook_position; truck_attrs[0].index = SCS_U32_NIL;
		truck_attrs[0].value.type = SCS_VALUE_TYPE_fvector; truck_attrs[0].value.value_fvector.z = 1.56f;
		scs_telemetry_configuration_t truck_cfg = {SCS_TELEMETRY_CONFIG_truck, truck_attrs};
		fire_event(SCS_TELEMETRY_EVENT_configuration, &truck_cfg);
		scs_named_value_t a[6] = {};
		a[0].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_hook_position; a[0].index = SCS_U32_NIL; a[0].value.type = SCS_VALUE_TYPE_fvector; a[0].value.value_fvector.z = -5.51f;
		a[1].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_count; a[1].index = SCS_U32_NIL; a[1].value.type = SCS_VALUE_TYPE_u32; a[1].value.value_u32.value = 2;
		a[2].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_position; a[2].index = 1; a[2].value.type = SCS_VALUE_TYPE_fvector; a[2].value.value_fvector.x = 1.0f; a[2].value.value_fvector.z = 3.2f;
		a[3].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_body_type; a[3].index = SCS_U32_NIL; a[3].value.type = SCS_VALUE_TYPE_string; a[3].value.value_string.value = "curtainside";
		a[4].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_wheel_position; a[4].index = 99; a[4].value.type = SCS_VALUE_TYPE_fvector;   // out of range: ignored
		scs_telemetry_configuration_t cfg = {"trailer.0", a};
		fire_event(SCS_TELEMETRY_EVENT_configuration, &cfg);
		scs_telemetry_configuration_t bad = {"trailer.17", a};
		fire_event(SCS_TELEMETRY_EVENT_configuration, &bad);                                         // beyond the slots: ignored
		scs_value_t v = {}; v.type = SCS_VALUE_TYPE_dplacement;
		v.value_dplacement.position.x = -31230.0; v.value_dplacement.position.z = 18770.0; v.value_dplacement.orientation.heading = 0.2f;
		push_channel("trailer.0.world.placement", v);
		v = {}; v.type = SCS_VALUE_TYPE_bool; v.value_bool.value = 1;
		push_channel("trailer.0.connected", v);
		fire_event(SCS_TELEMETRY_EVENT_frame_end, nullptr);
		tp_trailers_t tr = {};
		CHECK(read_trailers(tr) && tr.magic == TP_TRAILERS_MAGIC && tr.layout_version == TP_TRAILERS_LAYOUT_VERSION, "trailers block readable");
		CHECK(tr.truck_hook[2] == 1.56f, "truck hook %.2f", tr.truck_hook[2]);
		const tp_trailer_t &t0 = tr.trailers[0];
		CHECK(t0.has_config == 1 && t0.connected == 1 && t0.hook[2] == -5.51f && t0.wheel_count == 2, "trailer 0 config (hook %.2f, %u wheels)", t0.hook[2], t0.wheel_count);
		CHECK(t0.wheels[1][0] == 1.0f && t0.wheels[1][2] == 3.2f && strcmp(t0.body_type, "curtainside") == 0, "trailer 0 wheel and body '%s'", t0.body_type);
		CHECK(t0.x == -31230.0 && t0.z == 18770.0 && t0.heading == 0.2f, "trailer 0 placement");
		CHECK(tr.trailers[1].has_config == 0 && tr.trailers[1].connected == 0, "trailer 1 empty");
		scs_telemetry_configuration_t none = {"trailer.0", nullptr};
		fire_event(SCS_TELEMETRY_EVENT_configuration, &none);
		CHECK(read_trailers(tr) && tr.trailers[0].has_config == 0, "trailer 0 gone after an empty configuration");
	}

	// 2) clamping and NaN
	cw.write(true, 5.0f, -1.0f, 2.0f, 0);
	in = poll_input();
	CHECK(in[0] == -1.0f && in[1] == 0.0f && in[2] == 1.0f, "values clamped (%.2f %.2f %.2f)", in[0], in[1], in[2]);
	cw.write(true, NAN, 0.2f, 0.0f, 0);
	in = poll_input();
	CHECK(in[0] == 0.0f, "NaN steering -> 0");

	// 3) master disable
	cw.write(false, 0.3f, 0.3f, 0.3f, TP_BTN_RBLINKER);
	in = poll_input();
	CHECK(in[0] == 0.0f && in[1] == 0.0f && in[2] == 0.0f && in[4] == 0.0f, "enable=0 -> all neutral");

	// 4) watchdog: heartbeat stops
	cw.write(true, 0.4f, 0.0f, 0.0f, 0);
	in = poll_input();
	CHECK(fabsf(in[0] + 0.4f) < 1e-6f, "fresh heartbeat -> 0.4");
	Sleep(TP_CONTROL_TIMEOUT_MS + 100);
	cw.write(true, 0.4f, 0.0f, 0.0f, 0, /*beat*/ false);
	in = poll_input();
	CHECK(in[0] == 0.0f, "stale heartbeat (%u ms) -> neutral (got %.3f)", TP_CONTROL_TIMEOUT_MS + 100, in[0]);
	cw.write(true, 0.4f, 0.0f, 0.0f, 0);
	in = poll_input();
	CHECK(fabsf(in[0] + 0.4f) < 1e-6f, "heartbeat resumes -> 0.4 again");

	// 5) pause
	fire_event(SCS_TELEMETRY_EVENT_paused, nullptr);
	CHECK(read_telemetry(t) && t.paused == 1, "paused flag published immediately");

	tel_shutdown();
	inp_shutdown();
	cw.close();
	FreeLibrary(m);
	CHECK(true, "shutdown + unload");
	return 0;
}

int main(int argc, char **argv)
{
	const char *dll = argc > 1 ? argv[1] : "truckpilot.dll";
	for (int cycle = 1; cycle <= 2; ++cycle) run_cycle(dll, cycle);  // the game may init/shutdown repeatedly
	printf(g_failures ? "\n%d FAILURE(S)\n" : "\nALL CHECKS PASSED\n", g_failures);
	return g_failures ? 1 : 0;
}
