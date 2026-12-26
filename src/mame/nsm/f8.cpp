// license:BSD-3-Clause
// copyright-holders: Styne13, stonedDiscord
/******************************************************************************

F8 Hardware:
- Fairchild F3850 CPU
- 3x2KB EPROMs for program code (A6, A7, A8)
- Fairchild F3853 SMI for I/O and interrupt handling
- GI ER1400 serial EAROM (100x14 bits)
- MK50240 top octave sound generator on 2nd pcb

PCB markings: Ersatzteil-Nr. 111 147, Sach-Nr. 217 438.

  _______________________________________________________________________________________________
  | [Service-Connector]                 [3853PC SMI]     |A|    |A| |A|      [RST-BTN] [SERV-SW] |
  |                                                      |6|    |7| |8|      [74LS03] [74LS??]   |
  | [ER1400]  [74LS???] [74LS???]       [3850PC CPU]     [74LS139] [74LS155] [74LS00]            |
  |                                                                                              |
  | [74LS244]? [74LS244]? [74LS244]?                      [74LS374] [74LS374] [74LS374]? [74LS??]|
  |                                 [74LS7?][XTAL][74LS04]                                       |
  | [74LS244]? [74LS245]? [74LS244]?                      [74LS374] [74LS374] [74LS374]?         |
  |=== edge connector 01 (31pin)================================edge connector 02 (49 pin)=======|

TODO: Peripheral decoding is incomplete: Other input bits. Top disc position after a kick. Clock frequency has to be validated on the board. Identify external inerrupt source for F3853.

*******************************************************************************/

#define LOG_MOTOR (1U << 1)

//#define VERBOSE (LOG_GENERAL | LOG_MOTOR)
#include "emu.h"

#include "cpu/f8/f8.h"
#include "machine/clock.h"
#include "machine/er1400.h"
#include "machine/f3853.h"
#include "sound/beep.h"
#include "video/pwm.h"

#include "speaker.h"

#include <algorithm>

#include "logmacro.h"

#include "nsmf8.lh"
#include "rtduplex.lh"

namespace {

struct coin_lanes
{
	u8 a_group, a_bit;
	u8 b_group, b_bit;
};

constexpr coin_lanes COIN_LANES[4] =
{
	{ 2, 6, 1, 4 }, // 10 Pf
	{ 2, 4, 2, 5 }, // 1 DM
	{ 2, 3, 1, 0 }, // 2 DM
	{ 2, 2, 1, 1 }  // 5 DM
};

// Estimated disc geometry and dynamics. An angle is a fraction of a revolution in units of
// 2^-32, a velocity is the angle change per millisecond.
constexpr u32 DISC_DETENTS = 12;            // one per symbol
constexpr s32 DISC_SPEED = s32((u64(1) << 32) * 2 / 1'000);   // two revolutions per second

// The ROM only kicks the top disc for about 80 ms to flip between bell and crown, which has
// to move it by one detent, so it is driven more softly than the other discs.
constexpr s32 DISC_ACCEL[4] = { DISC_SPEED / 60, DISC_SPEED / 60, DISC_SPEED / 60, DISC_SPEED / 120 };
// The ROM commands the stop when a disc reaches its target and faults if the disc runs on, so
// the reverse torque has to stop it within a small fraction of a detent.
constexpr s32 DISC_BRAKE[4] = { DISC_SPEED / 2, DISC_SPEED / 2, DISC_SPEED / 2, DISC_SPEED / 60 };

// The latch at 0x9000 drives a top octave sound generator (MK50240).
constexpr u32 TONE_CLOCK = 128'700;
constexpr u32 TONE_DIVIDERS[8] = { 478, 426, 379, 358, 319, 284, 253, 239 };

constexpr s32 move_towards(s32 value, s32 target, s32 step)
{
	return (value < target) ? std::min(value + step, target) : std::max(value - step, target);
}

constexpr u32 nearest_detent(u32 angle)
{
	u64 const detent = ((u64(angle) * DISC_DETENTS) + (u64(1) << 31)) >> 32;
	return u32((detent << 32) / DISC_DETENTS);
}

constexpr double disc_position(u32 angle)
{
	return angle * (DISC_DETENTS / 4294967296.0);
}

// A slot lets the light through, so the photo transistor conducts and the bit is set. The
// slot of a detent reaches a quarter of a detent to either side of it.
constexpr u8 disc_optos(u32 angle)
{
	u64 const position = (u64(angle) * DISC_DETENTS) + 0x4000'0000;
	if (u32(position) >= 0x8000'0000)
		return 0x00;

	// detent 0 is home, the others alternate
	u32 const detent = u32(position >> 32) % DISC_DETENTS;
	return !detent ? 0x03 : BIT(detent, 0) ? 0x02 : 0x01;
}

class nsmf8_state : public driver_device
{
public:
	nsmf8_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		m_maincpu(*this, "maincpu"),
		m_f3853(*this, "f3853"),
		m_earom(*this, "earom"),
		m_display(*this, "display"),
		m_tones(*this, "tone%u", 0U),
		m_buttons(*this, "BUTTONS"),
		m_payout(*this, "PAYOUT"),
		m_tubes(*this, "TUBES"),
		m_risk_lamps(*this, "lamp_risk%u", 1U),
		m_start_lamp(*this, "lamp_start"),
		m_stop_lamp(*this, "lamp_stop"),
		m_payout_coils(*this, "coil_payout%u", 0U)
	{ }

	void nsmf8(machine_config &config) ATTR_COLD;

	DECLARE_INPUT_CHANGED_MEMBER(coin_inserted);
	DECLARE_INPUT_CHANGED_MEMBER(power_off);

protected:
	virtual void machine_start() override ATTR_COLD;

private:
	required_device<f8_cpu_device> m_maincpu;
	required_device<f3853_device> m_f3853;
	required_device<er1400_device> m_earom;
	required_device<pwm_display_device> m_display;
	required_device_array<beep_device, 8> m_tones;
	required_ioport m_buttons;
	required_ioport m_payout;
	required_ioport m_tubes;
	output_finder<13> m_risk_lamps;
	output_finder<> m_start_lamp;
	output_finder<> m_stop_lamp;
	output_finder<3> m_payout_coils;

	u8 m_digit_select = 7;
	u8 m_segments[2] = { 0xff, 0xff };
	u8 m_port1 = 0xff;
	u8 m_inputs[4] = { 0, 0, 0, 0 };

	emu_timer *m_coin_timer = nullptr;
	u8 m_coin_type = 0;
	u8 m_coin_step = 0;
	bool m_coin_active = false;

	emu_timer *m_power_timer = nullptr;
	bool m_earom_clock = false;
	bool m_earom_shifting = false;

	u8 m_risk_ladder_data = 0;
	u8 m_lamp_data = 0;

	u8 m_motor_lines = 0xff;
	u32 m_disc_angle[4] = { 0, 0, 0, 0 };
	s32 m_disc_velocity[4] = { 0, 0, 0, 0 };


	TIMER_CALLBACK_MEMBER(coin_step);
	TIMER_CALLBACK_MEMBER(power_down);
	void set_coin_lanes(u8 state);

	TIMER_CALLBACK_MEMBER(motor_tick);
	void motor_lines_w(u8 data);

	void nsmf8_mem(address_map &map) ATTR_COLD;
	void nsmf8_io(address_map &map) ATTR_COLD;

	u8 port0_r();
	u8 port1_r();
	void port1_w(u8 data);
	void digit_select_w(u8 data);
	template <u32 N> void segments_w(u8 data);
	void update_display();
	void risk_ladder_w(u8 data);
	void update_risk_lamps();
	void lamps_w(u8 data);
	void update_lamps();
	void sound_w(u8 data);
};

void nsmf8_state::machine_start()
{
	save_item(NAME(m_digit_select));
	save_item(NAME(m_segments));
	save_item(NAME(m_port1));
	save_item(NAME(m_inputs));
	save_item(NAME(m_coin_type));
	save_item(NAME(m_coin_step));
	save_item(NAME(m_coin_active));
	save_item(NAME(m_earom_clock));
	save_item(NAME(m_earom_shifting));
	save_item(NAME(m_risk_ladder_data));
	save_item(NAME(m_lamp_data));
	save_item(NAME(m_motor_lines));
	save_item(NAME(m_disc_angle));
	save_item(NAME(m_disc_velocity));

	m_coin_timer = timer_alloc(FUNC(nsmf8_state::coin_step), this);
	m_power_timer = timer_alloc(FUNC(nsmf8_state::power_down), this);
	timer_alloc(FUNC(nsmf8_state::motor_tick), this)->adjust(attotime::from_msec(1), 0, attotime::from_msec(1));
	machine().save().register_postload(save_prepost_delegate(FUNC(nsmf8_state::update_risk_lamps), this));
	update_risk_lamps();
	machine().save().register_postload(save_prepost_delegate(FUNC(nsmf8_state::update_lamps), this));
	update_lamps();
}

/*******************************************************************************
    Address Maps
*******************************************************************************/

void nsmf8_state::nsmf8_mem(address_map &map)
{
	map(0x0000, 0x17ff).rom().region("maincpu", 0);
	map(0x0000, 0x0000).w(FUNC(nsmf8_state::motor_lines_w));
	map(0x0800, 0x0800).w(FUNC(nsmf8_state::segments_w<0>));
	map(0x1800, 0x1800).w(FUNC(nsmf8_state::lamps_w));
	map(0x3000, 0x3000).w(FUNC(nsmf8_state::segments_w<1>));
	map(0x5000, 0x5000).w(FUNC(nsmf8_state::digit_select_w));
	map(0x7000, 0x7000).w(FUNC(nsmf8_state::risk_ladder_w));
	map(0x9000, 0x9000).w(FUNC(nsmf8_state::sound_w));
}

void nsmf8_state::nsmf8_io(address_map &map)
{
	map(0x00, 0x00).r(FUNC(nsmf8_state::port0_r));
	map(0x01, 0x01).rw(FUNC(nsmf8_state::port1_r), FUNC(nsmf8_state::port1_w));
	/* F3853 I/O ports for program/data bus access */
	map(0x0c, 0x0f).rw(m_f3853, FUNC(f3853_device::read), FUNC(f3853_device::write));
}

/*******************************************************************************
    Input Ports
*******************************************************************************/

static INPUT_PORTS_START( nsmf8 )
	PORT_START("COINS")
	PORT_BIT( 0x01, IP_ACTIVE_HIGH, IPT_COIN1 ) PORT_NAME("Coin 10 Pf") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(nsmf8_state::coin_inserted), 0)
	PORT_BIT( 0x02, IP_ACTIVE_HIGH, IPT_COIN2 ) PORT_NAME("Coin 1 DM") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(nsmf8_state::coin_inserted), 1)
	PORT_BIT( 0x04, IP_ACTIVE_HIGH, IPT_COIN3 ) PORT_NAME("Coin 2 DM") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(nsmf8_state::coin_inserted), 2)
	PORT_BIT( 0x08, IP_ACTIVE_HIGH, IPT_COIN4 ) PORT_NAME("Coin 5 DM") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(nsmf8_state::coin_inserted), 3)

	PORT_START("BUTTONS")
	PORT_BIT( 0x3f, IP_ACTIVE_HIGH, IPT_UNUSED )
	PORT_BIT( 0x40, IP_ACTIVE_HIGH, IPT_START1 ) // also stops the discs
	PORT_BIT( 0x80, IP_ACTIVE_HIGH, IPT_GAMBLE_D_UP ) // risk ladder

	PORT_START("PAYOUT")
	PORT_BIT( 0xfd, IP_ACTIVE_HIGH, IPT_UNUSED )
	PORT_BIT( 0x02, IP_ACTIVE_HIGH, IPT_GAMBLE_PAYOUT )

	PORT_START("TUBES")
	PORT_CONFNAME( 0x01, 0x01, "1 DM and 10 Pf tube level" )
	PORT_CONFSETTING(    0x00, "Low" )
	PORT_CONFSETTING(    0x01, "OK" )
	PORT_CONFNAME( 0x02, 0x02, "5 DM tube level" )
	PORT_CONFSETTING(    0x00, "Low" )
	PORT_CONFSETTING(    0x02, "OK" )
	PORT_CONFNAME( 0x04, 0x04, "2 DM tube level" )
	PORT_CONFSETTING(    0x00, "Low" )
	PORT_CONFSETTING(    0x04, "OK" )
	PORT_BIT( 0x78, IP_ACTIVE_HIGH, IPT_UNUSED )
	// the ROM does not pay out without this input, its source is unknown
	PORT_CONFNAME( 0x80, 0x80, "Payout enable" )
	PORT_CONFSETTING(    0x00, DEF_STR( Off ) )
	PORT_CONFSETTING(    0x80, DEF_STR( On ) )

	PORT_START("POWER")
	PORT_BIT( 0x01, IP_ACTIVE_HIGH, IPT_POWER_OFF ) PORT_NAME("Power Off (save to EAROM)") PORT_TOGGLE PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(nsmf8_state::power_off), 0)
INPUT_PORTS_END


INPUT_CHANGED_MEMBER(nsmf8_state::coin_inserted)
{
	if (newval && !m_coin_active)
	{
		m_coin_type = param;
		m_coin_step = 0;
		m_coin_active = true;
		m_coin_timer->adjust(attotime::zero);
	}
}

INPUT_CHANGED_MEMBER(nsmf8_state::power_off)
{
	if (newval)
	{
		// the ROM needs about 150 ms to save
		m_inputs[2] |= 0x80;
		m_power_timer->adjust(attotime::from_msec(500));
	}
	else
	{
		m_power_timer->adjust(attotime::never);
		m_inputs[2] &= 0x7f;
		m_maincpu->set_input_line(INPUT_LINE_RESET, CLEAR_LINE);
	}
}

TIMER_CALLBACK_MEMBER(nsmf8_state::power_down)
{
	// keep the CPU off, or it would restore and erase the EAROM again
	m_maincpu->set_input_line(INPUT_LINE_RESET, ASSERT_LINE);

	motor_lines_w(0xff);
	sound_w(0);
	lamps_w(0);
	risk_ladder_w(0);
	digit_select_w(0);
	m_display->matrix(0, 0);
}

void nsmf8_state::set_coin_lanes(u8 state)
{
	// state bit 0 = line A, bit 1 = line B
	coin_lanes const &lanes = COIN_LANES[m_coin_type];

	auto const set_lane = [this] (u8 group, u8 bit, bool on)
	{
		if (on)
			m_inputs[group] |= 1U << bit;
		else
			m_inputs[group] &= u8(~(1U << bit));
	};

	set_lane(lanes.a_group, lanes.a_bit, BIT(state, 0));
	set_lane(lanes.b_group, lanes.b_bit, BIT(state, 1));
}

TIMER_CALLBACK_MEMBER(nsmf8_state::coin_step)
{
	// B first, then both, then A. Each step has to be short (about four 60 Hz frames).
	static constexpr u8 STEPS[3] = { 0b10, 0b11, 0b01 };

	if (m_coin_step < std::size(STEPS))
	{
		set_coin_lanes(STEPS[m_coin_step++]);
		m_coin_timer->adjust(attotime::from_msec(67));
	}
	else
	{
		set_coin_lanes(0);
		m_coin_active = false;
	}
}

void nsmf8_state::motor_lines_w(u8 data)
{
	if (data != m_motor_lines)
	{
		LOGMASKED(LOG_MOTOR, "%s: motor lines %02x, discs at %.2f %.2f %.2f %.2f detents\n", machine().describe_context(), data,
				disc_position(m_disc_angle[0]), disc_position(m_disc_angle[1]), disc_position(m_disc_angle[2]), disc_position(m_disc_angle[3]));
	}
	m_motor_lines = data;
}

TIMER_CALLBACK_MEMBER(nsmf8_state::motor_tick)
{
	u8 optos = 0;
	for (u32 i = 0; i < 4; i++)
	{
		bool const select = BIT(m_motor_lines, 2 * i + 1);
		bool const strobe = BIT(m_motor_lines, 2 * i);

		// The ROM only selects reverse for a few milliseconds to stop a disc, so it is
		// treated as a brake and the disc never turns backwards.
		s32 const target = (strobe || select) ? 0 : DISC_SPEED;

		s32 &velocity = m_disc_velocity[i];
		velocity = move_towards(velocity, target, target ? DISC_ACCEL[i] : DISC_BRAKE[i]);
		m_disc_angle[i] += u32(velocity);

		if (select && strobe && (velocity == 0))
			m_disc_angle[i] = nearest_detent(m_disc_angle[i]);

		optos |= u8(disc_optos(m_disc_angle[i]) << (2 * i));
	}
	m_inputs[3] = optos;
}

void nsmf8_state::port1_w(u8 data)
{
	m_port1 = data;

	// BIT 6 = clock, bits 0-2 = command
	u8 const command = BIT(~data, 0, 3);
	bool clock = BIT(data, 6);

	if (clock)
		LOGMASKED(LOG_GENERAL, "%s: ER1400 port-1 edge command=%u data=%u\n", machine().describe_context(), command, BIT(~data, 7));

	m_earom->c1_w(BIT(~data, 2));
	m_earom->c2_w(BIT(~data, 1));
	m_earom->c3_w(BIT(~data, 0));
	// release the data line while the ER1400 drives it
	m_earom->data_w((command == 5) ? 1 : BIT(~data, 7));

	// hold back the first clock of a shift out sequence (see the notes at the top)
	bool const rising = clock && !m_earom_clock;
	m_earom_clock = clock;
	if (command != 5)
		m_earom_shifting = false;
	else if (rising && !m_earom_shifting)
	{
		m_earom_shifting = true;
		clock = false;
	}
	m_earom->clock_w(clock);
}

u8 nsmf8_state::port1_r()
{
	// Port pins read back as the output latch.
	return m_port1;
}

u8 nsmf8_state::port0_r()
{
	// Port 1 bits 3-4 select the input group.
	u32 const group = BIT(m_port1, 3, 2);
	u8 data = m_inputs[group];
	switch (group)
	{
	case 0:
		data |= m_tubes->read();
		break;
	case 1:
		data |= m_buttons->read();
		break;
	case 2:
		data |= m_payout->read();
		break;
	}

	// the EAROM data replaces bit 0 while it is shifted out, inverted as on the way in
	if (BIT(~m_port1, 0, 3) == 5)
		data = (data & 0xfe) | (m_earom->data_r() ^ 1);
	return data;
}

void nsmf8_state::digit_select_w(u8 data)
{
	// bits 0-2 = payout coils: 5 DM = 0 and 1, 2 DM = 0 and 2, 1 DM = 1, 10 Pf = 2
	for (u32 i = 0; i < 3; i++)
		m_payout_coils[i] = BIT(data, i);

	m_digit_select = BIT(data, 4, 3);
	update_display();
}

template <u32 N> void nsmf8_state::segments_w(u8 data)
{
	m_segments[N] = data;
	update_display();
}

void nsmf8_state::update_display()
{
	// The ROM scans seven positions on the first bus. Only positions 4/5
	// on the second bus carry the two-digit Chancen counter.
	// Outputs 0-2: special counter, 3-4: chance, 5-8: coins.
	// The ROM scans the four-digit credit on the even selects and the three-digit
	// special counter on the odd selects. Within each group a higher select is the
	// more significant digit, and the layout puts the least significant digit at the
	// highest output number (rightmost).
	static constexpr u8 DIGIT_MAP[7] = { 8u, 2u, 7u, 1u, 6u, 0u, 5u };
	u16 rows = 0;
	if (m_digit_select < 7)
		rows = 1U << DIGIT_MAP[m_digit_select];
	m_display->matrix_partial(0, 3, rows, ~m_segments[0] & 0x7f);
	// Only the four credit digits have a decimal point (bit 7, active low in the ROM).
	m_display->matrix_partial(5, 4, rows >> 5, ~m_segments[0] & 0xff);
	rows = 0;
	if (m_digit_select == 4 || m_digit_select == 5)
		rows = 1U << (m_digit_select == 4 ? 4 : 3);
	// Update only the two counter rows, preserving the first segment bus.
	m_display->matrix_partial(3, 2, rows >> 3, ~m_segments[1] & 0x7f);
}

void nsmf8_state::risk_ladder_w(u8 data)
{
	m_risk_ladder_data = data;
	update_risk_lamps();
}

void nsmf8_state::update_risk_lamps()
{
	static constexpr u8 SELECTOR_CODES[13] =
	{
		0x0b, 0x0f, 0x03, 0x0e, 0x02, 0x0d, 0x01,
		0x06, 0x05, 0x04, 0x0a, 0x09, 0x08
	};
	u8 const selector = BIT(m_risk_ladder_data, 3, 4);

	for (u32 lamp = 0; lamp < std::size(SELECTOR_CODES); ++lamp)
		m_risk_lamps[lamp] = (selector == SELECTOR_CODES[lamp]);
}

void nsmf8_state::lamps_w(u8 data)
{
	m_lamp_data = data;
	update_lamps();
}

void nsmf8_state::update_lamps()
{
	m_start_lamp = BIT(m_lamp_data, 0);
	m_stop_lamp = BIT(m_lamp_data, 3);
}

void nsmf8_state::sound_w(u8 data)
{
	for (u32 i = 0; i < 8; i++)
		m_tones[i]->set_state(BIT(data, i));
}

void nsmf8_state::nsmf8(machine_config &config)
{
	// Separate 3850 CPU and 3853 SMI.
	F8(config, m_maincpu, 1'000'000);
	m_maincpu->set_addrmap(AS_PROGRAM, &nsmf8_state::nsmf8_mem);
	m_maincpu->set_addrmap(AS_IO, &nsmf8_state::nsmf8_io);

	F3853(config, m_f3853, 1'000'000);
	m_f3853->int_req_callback().set_inputline(m_maincpu, F8_INPUT_LINE_INT_REQ);
	m_maincpu->int_cycle_callback().set(m_f3853, FUNC(f3853_device::int_acknowledge));

	CLOCK(config, "extint", 50).signal_handler().set(m_f3853, FUNC(f3853_device::ext_int_w));

	ER1400(config, m_earom);

	PWM_DISPLAY(config, m_display).set_size(9, 8);
	m_display->set_segmask(0x1ff, 0x7f);
	m_display->set_segmask(0x1e0, 0xff); // credit digits have a decimal point
	config.set_default_layout(layout_nsmf8);

	SPEAKER(config, "mono").front_center();
	for (u32 i = 0; i < 8; i++)
		BEEP(config, m_tones[i], TONE_CLOCK / TONE_DIVIDERS[i]).add_route(ALL_OUTPUTS, "mono", 0.12);
}

ROM_START( rtduplex )
	ROM_REGION( 0x1800, "maincpu", 0 )
	ROM_LOAD( "a111156.a6", 0x0000, 0x0800, CRC(80cfba5d) SHA1(26c65501806b630173ef8db424c7fcfe21958082) )
	ROM_LOAD( "a111157.a7", 0x0800, 0x0800, CRC(5755b22b) SHA1(56602a117d2418e24b27e95a4ecf26b8045f2d94) )
	ROM_LOAD( "a111158.a8", 0x1000, 0x0800, CRC(d5eb9bc5) SHA1(3742ebfada503a756be5a8851950250c4d8af51b) )
ROM_END

} // anonymous namespace


/*******************************************************************************
    Drivers
*******************************************************************************/

//   YEAR  NAME       PARENT  MACHINE    INPUT      CLASS           INIT        COMPANY, FULLNAME, FLAGS
GAMEL( 1981, rtduplex, 0, nsmf8, nsmf8, nsmf8_state, empty_init, ROT0, "NSM", "Rotamint Duplex", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND | MACHINE_MECHANICAL | MACHINE_REQUIRES_ARTWORK, layout_rtduplex)
