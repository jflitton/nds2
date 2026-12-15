// license:BSD-3-Clause
// copyright-holders:Jeff Flitton
/***************************************************************************

    Intel NDS-II Network Resource Manager (NRM)

    The NRM is the file server of Intel's NDS-II network.  Its card cage
    holds a CPIO (I/O processor, D8088 + D8089), a CSU (Central Storage
    Unit: main memory behind an 8741 UPI and a map RAM), an SPU (Slave
    Processing Unit, 8086), an iSBC 215 Winchester controller and an
    Ethernet board set.  It runs iNDX: OS88 on the CPIO plus a program
    OS88 loads for the SPU.

    Everything here comes from the ROMs and from OS88's own code.

    Multibus memory (as the boot image and the ROMs use it)
      20000-2FFFF  the CPIO's 64 KB, dual-ported: the CPIO sees it at 00000.
                   The CPIO's power-up test writes the SPU mailbox at
                   0000:F000 and the SPU reads it at 2000:F000.
      40000-5FFFF  the SPU's 128 KB, dual-ported: the SPU sees it at 00000.
                   OS88 starts the SPU by writing its INT 5 vector at 40014
                   and ringing the SPU's doorbell.
      30000-3FFFF, 60000-  CSU.  The holes are presumably what its map RAM is
                   for; the size is a configuration option here.  On the
                   real board (CPIO diagnostic ROM, before Intel's power-up
                   test) the CSU answers at 60000-DFFFF, exactly its 512 KB,
                   and not at 30000-3FFFF.  The boot image starts at 3F000
                   and the real machine boots, so the power-up test
                   presumably maps CSU memory there [inferred]; this model
                   always has it.
      Nothing else answers.  An empty Multibus reads 00h here: the data
      lines are active low with pull-ups.  The real board's empty blocks
      read back neither the test pattern nor FFh.

    CPIO (8088)
      F8000-FFFFF  ROMs 106184 (boot), 106183 (power-up test), 106181
                   (monitor), 106182 (reset stub)
      FFE0/1  8259A master  ICW1 19 (level), vectors 38-3F, slaves on IR6/IR7
              IR0 = 8253 counter 2 (OS88's ~50 ms tick)
      FFE2/3  8259A slave   ICW1 11 (edge),  vectors 40-47, ID 6
              IR3 = console 8251 (OS88 level 11), IR6 = doorbell (level 14)
      FFE4/5  8259A slave   ICW1 19 (level), vectors 48-4F, ID 7
      FFE6/7  8251A console, 2400 8N1 (8253 counter 0, divisor 20h), rear
              port 2.  Its clocks come from jumpers E43-E44 (transmit) and
              E40-E41 (receive); set one position off, the real console was
              silent.
      FFE8-B  8253, 1.2288 MHz (confirmed on the real machine)
      FFEC    System Configuration Switches S2-1..S2-8, switch n+1 = bit n,
              ON = 1 (Series IV Installation & Checkout 121757-005,
              Table 3-1): S2-5..7 boot device, S2-3/4 unit, S2-8 network
              boot.  60h (S2-6 + S2-7) = Wini_P35, the Priam.
      FFEE    74LS259 latch U52 (Series IV schematic 135283 sheet 6):
              Q0 = CPIO LED (0 = on), Q1-Q5 = test points DTP1-5,
              Q5 = 8272 reset (VTEST/FDC RESET), Q6 = keyboard reset,
              Q7 = floppy motor (FD MOTOR CNTL).  Q1-Q4 also drive
              KYBD INT 85, MOD RATE SLCT, MOD FREQ SLCT and INT CTS/.
      FFF0/1  8272 TC (FDC TERM), pulsed by a write
      FFF2/3  8272 DACK/: the 8089 moves floppy data through here
      FFF4/5  8272 floppy controller (status, data)
      FFF6/7  8741 U95 (106122-001), the CRT UPI: data bytes are characters
              for an 80-column screen; commands 08-0B read its ROM, 0C tests
              its RAM.  T0 is its retrace input.
      FFF8/9  8741 U143 (104606-001), the second UPI (printer and keyboard
              side).  The power-up test checksums its ROM (commands 08-0B,
              sum 0) and tests its RAM (0C).  Both run the Series IV dumps:
              the same part numbers as the NRM's chips.  The 104606 dump
              passes the test's checksum; the 106122 dump sums to A7h where
              the Series IV checkout manual expects 0.
      FFFC    the CPIO's doorbell FIFO (read; OS88 drains it with 16 reads)
      FFFE/F  8089 channel attention, A0 = SEL (init on FFFF, channel 1 on FFFE)
      0060/1  CSU 8741 status/data (undumped; modelled from an analyzer
              trace of the real one, see csu_r)
      00D2    rings the SPU (writes its doorbell FIFO)
      00EF    from the SPU or comm board: rings the CPIO.  From the CPIO
              itself: acknowledges the ring (OS88's level-14 task writes 0
              here, then rescans its request slots; it never reads FFFC
              after start-up)
      2063    iSBC 215 wake-up port; Wake-Up Block at 20630

    SPU (8086), from its ROM (106133/106132, SPU Boot/Powerup V2.0)
      FE000-FFFFF ROM.  Peripherals on the low byte of even addresses:
      FF00/2  8259A master, vectors 00-07: IR1 8251, IR2 8253 counter 0,
              IR3 counter 1, IR5 doorbell FIFO not empty, IR6 slave,
              IR7 memory parity
      FF10/2  8259A slave, vectors 08-0F (the SPU's iNDX: 40-47); IR2 =
              iSBC 215 (the SPU program's Winchester level is 10)
      FF20-6  8253      FF30/2  8251
      FF40    latch: bit 6 = write bad parity, data unchanged (the self-test
              writes E0 to plant a parity error, A0 for normal); a read
              clears the error
      FF56    unknown (programmed A6 04 0C 08 0B)
      FF60    self-test result (C0 = pass, 40 | code = fail)
      00D2    doorbell: a 16-deep, 4-bit FIFO (the ROM writes 0-15 and reads
              them back); writes from any processor push, SPU reads pop
      00D4    memory parity status (bit 0 = error), write clears
      00EF    rings the CPIO;  2063  iSBC 215 wake-up (the SPU's iNDX drives
              the disk; it also probes 2064-2066 and an HD-5440 at 68h)
    After its self-test the SPU waits for 99h at 2000:F000, registers itself
    in the list at [2000:F002], and waits for INT 5 with only IR5 unmasked.

    iSBC 215B: isbc_215b.cpp (an 8089 running the NRM board's own firmware).
    Machine nrmc has the command-level 215 instead (isbc215_cmd.cpp): no
    8089, the model for the Multibus-FPGA card's solid-state 215.
    iSBC 550 Ethernet controller: isbc550.cpp (an 8088 running its DLL
    firmware, plus the SerDes board), board ID 2, rung at Multibus I/O 00A4.


    Not modelled: the CPIO's 8275 (U95's T0 gets a 60 Hz stand-in for its
    retrace), the CSU's map (fixed here), the network beyond the comm
    board.  Every access to an unmapped port is logged.

***************************************************************************/

#include "emu.h"

#include "isbc215_cmd.h"
#include "isbc_215b.h"
#include "isbc550.h"
#include "nrm_term.h"

#include "bus/rs232/rs232.h"
#include "imagedev/floppy.h"
#include "cpu/i8089/i8089.h"
#include "cpu/i86/i86.h"
#include "cpu/mcs48/mcs48.h"
#include "machine/74259.h"
#include "machine/clock.h"
#include "machine/i8251.h"
#include "machine/pic8259.h"
#include "machine/pit8253.h"
#include "machine/upd765.h"


#define LOG_UNMAPPED (1U << 1)
#define LOG_CSU      (1U << 2)
#define LOG_FIFO     (1U << 3)
#define LOG_SPU      (1U << 4)

#define VERBOSE (LOG_GENERAL | LOG_UNMAPPED | LOG_CSU | LOG_FIFO | LOG_SPU)
#include "logmacro.h"

#define LOGUNMAPPED(...) LOGMASKED(LOG_UNMAPPED, __VA_ARGS__)
#define LOGCSU(...)      LOGMASKED(LOG_CSU, __VA_ARGS__)
#define LOGFIFO(...)     LOGMASKED(LOG_FIFO, __VA_ARGS__)
#define LOGSPU(...)      LOGMASKED(LOG_SPU, __VA_ARGS__)


namespace {

class nrm_state : public driver_device
{
public:
	nrm_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "cpio")
		, m_pic(*this, "pic%u", 0U)
		, m_usart(*this, "usart")
		, m_pit(*this, "pit")
		, m_latch(*this, "latch")
		, m_isbc215(*this, "isbc215")
		, m_isbc215c(*this, "isbc215c")
		, m_iop(*this, "cpio_iop")
		, m_u95(*this, "u95")
		, m_u143(*this, "u143")
		, m_fdc(*this, "fdc")
		, m_floppy(*this, "fdc:0")
		, m_spu(*this, "spu")
		, m_spic(*this, "spu_pic%u", 0U)
		, m_spit(*this, "spu_pit")
		, m_susart(*this, "spu_usart")
		, m_comm(*this, "comm")
		, m_bootsel(*this, "S2")
		, m_config(*this, "CONFIG")
		, m_led(*this, "cpio_led")
	{ }

	void nrm(machine_config &config) ATTR_COLD;
	void nrmc(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	enum { CPIO = 0, SPU = 1, COMM = 2 };

	void cpio_mem(address_map &map) ATTR_COLD;
	void cpio_io(address_map &map) ATTR_COLD;
	void iop_mem(address_map &map) ATTR_COLD;
	void iop_io(address_map &map) ATTR_COLD;
	void spu_mem(address_map &map) ATTR_COLD;
	void spu_io(address_map &map) ATTR_COLD;

	// the Multibus as seen by the comm board, for addresses and ports it doesn't decode itself
	uint8_t mb_r(offs_t offset);
	void mb_w(offs_t offset, uint8_t data);
	uint8_t mb_io_r(offs_t offset);
	void mb_io_w(offs_t offset, uint8_t data);

	template <int P> uint8_t unmapped_mem_r(offs_t offset);
	template <int P> void unmapped_mem_w(offs_t offset, uint8_t data);
	uint8_t cpio_unmapped_io_r(offs_t offset);
	void cpio_unmapped_io_w(offs_t offset, uint8_t data);
	uint16_t spu_unmapped_io_r(offs_t offset, uint16_t mem_mask);
	void spu_unmapped_io_w(offs_t offset, uint16_t data, uint16_t mem_mask);

	uint8_t csu_r(offs_t offset);
	void csu_w(offs_t offset, uint8_t data);
	void latch_w(uint8_t data);
	void fd_motor_w(int state);
	uint8_t cpio_slave_ack(offs_t offset);
	uint8_t spu_slave_ack(offs_t offset);

	// doorbell FIFOs (16 x 4 bits): 0 = the CPIO's (read at FFFC), 1 = the SPU's (00D2)
	void fifo_push(int which, uint8_t data);
	uint8_t fifo_pop(int which);
	void fifo_irq(int which);
	void cpio_bell_ack();

	uint16_t spu_ram_r(offs_t offset, uint16_t mem_mask);
	void spu_ram_w(offs_t offset, uint16_t data, uint16_t mem_mask);
	void spu_parity_error(bool state);
	uint8_t spu_latch_r();
	void spu_latch_w(uint8_t data);
	uint8_t spu_parity_r();
	void spu_parity_w(uint8_t data);

	void install_multibus();
	uint8_t bus_hang_r(offs_t offset);
	void bus_hang_w(offs_t offset, uint8_t data);
	void bus_hang(offs_t address);
	void log_summary();

	required_device<i8088_cpu_device> m_maincpu;
	required_device_array<pic8259_device, 3> m_pic;
	required_device<i8251_device> m_usart;
	required_device<pit8253_device> m_pit;
	required_device<ls259_device> m_latch;
	optional_device<isbc_215b_device> m_isbc215;      // nrm: the 215B running its firmware
	optional_device<isbc215_cmd_device> m_isbc215c;   // nrmc: the command-level 215
	void wake215(uint8_t data) { if (m_isbc215) m_isbc215->write(0, data); else m_isbc215c->write(data); }
	required_device<i8089_device> m_iop;
	required_device<upi41_cpu_device> m_u95;    // CRT UPI at FFF6/7
	required_device<upi41_cpu_device> m_u143;   // UPI at FFF8/9
	required_device<i8272a_device> m_fdc;
	required_device<floppy_connector> m_floppy;
	required_device<i8086_cpu_device> m_spu;
	required_device_array<pic8259_device, 2> m_spic;
	required_device<pit8253_device> m_spit;
	required_device<i8251_device> m_susart;
	required_device<isbc550_device> m_comm;
	required_ioport m_bootsel;
	required_ioport m_config;
	output_finder<> m_led;

	std::unique_ptr<uint8_t[]> m_cpio_ram;  // 64 KB: CPIO 00000, Multibus 20000
	std::unique_ptr<uint8_t[]> m_spu_ram;   // 128 KB: SPU 00000, Multibus 40000
	std::unique_ptr<uint8_t[]> m_csu_ram;   // indexed by Multibus address
	// The CSU's 8741 (csu_r): its command, the parameters still owed, the result
	uint8_t m_csu_cmd = 0;
	uint8_t m_csu_owed = 0;
	uint8_t m_csu_par[5] = { 0, 0, 0, 0, 0 };
	uint8_t m_csu_result = 0xff;
	bool m_csu_obf = false;
	bool m_csu_last_cmd = false;
	offs_t m_csu_top = 0;
	uint8_t m_mb_fault = 0;       // CONFIG "Multibus fault": MB_OK, MB_NO_LOOPBACK, MB_CPIO_HANGS
	bool m_cpio_hung = false;

	// SPU parity diagnostics: with FF40 bit 6 set, an SPU write leaves the data
	// alone and forces bad parity, so a later read of that byte is an error
	bool m_spu_parity_only = false;
	bool m_spu_parity_err = false;
	std::unique_ptr<uint8_t[]> m_spu_bad;   // 1 = bad parity stored

	uint8_t m_fifo[2][16];
	uint8_t m_fifo_count[2] = { 0, 0 };
	bool m_cpio_bell = false;   // CPIO doorbell request: set by a ring, cleared by the CPIO writing 00EF

	// per-port access counts, to log the first few of each and summarise at exit
	std::unique_ptr<uint32_t[]> m_io_rd[3];
	std::unique_ptr<uint32_t[]> m_io_wr[3];
	uint32_t m_mem_unmapped[3] = { 0, 0, 0 };
};


static constexpr offs_t CSU_MAX = 0xeffff;
enum : uint8_t { MB_OK = 0, MB_NO_LOOPBACK = 1, MB_CPIO_HANGS = 2 };   // CONFIG bits 3-4
static constexpr unsigned LOG_FIRST = 8;    // log this many accesses per unmapped port
static const char *const PNAME[3] = { "CPIO", "SPU", "COMM" };


//**************************************************************************
//  Address maps (RAM is installed in machine_start/machine_reset)
//**************************************************************************

void nrm_state::cpio_mem(address_map &map)
{
	map(0x00000, 0xfffff).rw(FUNC(nrm_state::unmapped_mem_r<CPIO>), FUNC(nrm_state::unmapped_mem_w<CPIO>));
	map(0xf8000, 0xfffff).rom().region("cpio", 0);
}

void nrm_state::cpio_io(address_map &map)
{
	map(0x0000, 0xffff).rw(FUNC(nrm_state::cpio_unmapped_io_r), FUNC(nrm_state::cpio_unmapped_io_w));

	map(0x0060, 0x0061).rw(FUNC(nrm_state::csu_r), FUNC(nrm_state::csu_w));
	map(0x00d2, 0x00d2).lw8(NAME([this] (uint8_t data) { fifo_push(SPU, data); }));
	map(0x00a4, 0x00a4).w(m_comm, FUNC(isbc550_device::wakeup_w));
	map(0x00ef, 0x00ef).lw8(NAME([this] (uint8_t data) { cpio_bell_ack(); }));
	map(0x2063, 0x2063).lw8(NAME([this] (uint8_t data) { wake215(data); }));

	map(0xffe0, 0xffe1).rw(m_pic[0], FUNC(pic8259_device::read), FUNC(pic8259_device::write));
	map(0xffe2, 0xffe3).rw(m_pic[1], FUNC(pic8259_device::read), FUNC(pic8259_device::write));
	map(0xffe4, 0xffe5).rw(m_pic[2], FUNC(pic8259_device::read), FUNC(pic8259_device::write));
	map(0xffe6, 0xffe7).rw(m_usart, FUNC(i8251_device::read), FUNC(i8251_device::write));
	map(0xffe8, 0xffeb).rw(m_pit, FUNC(pit8253_device::read), FUNC(pit8253_device::write));
	map(0xffec, 0xffec).portr("S2");
	map(0xffee, 0xffee).w(FUNC(nrm_state::latch_w));
	// FFF0/1 pulse the 8272's TC (FDC TERM) and FFF2/3 are its DACK/ (Series IV
	// schematic 135283 sheet 5).  The boot ROM's 8089 channel program moves the
	// data through FFF2 and writes FFF0 when its byte count runs out.
	map(0xfff0, 0xfff1).lw8(NAME([this] (uint8_t data) { m_fdc->tc_w(true); m_fdc->tc_w(false); }));
	map(0xfff2, 0xfff3).rw(m_fdc, FUNC(i8272a_device::dma_r), FUNC(i8272a_device::dma_w));
	map(0xfff4, 0xfff5).m(m_fdc, FUNC(i8272a_device::map));
	map(0xfff6, 0xfff7).rw(m_u95, FUNC(upi41_cpu_device::upi41_master_r), FUNC(upi41_cpu_device::upi41_master_w));
	map(0xfff8, 0xfff9).rw(m_u143, FUNC(upi41_cpu_device::upi41_master_r), FUNC(upi41_cpu_device::upi41_master_w));
	map(0xfffc, 0xfffc).lr8(NAME([this] () { return fifo_pop(CPIO); }));
	// 8089 channel attention; A0 drives SEL.  OS88 initialises with FFFF and
	// starts channel 1 with FFFE.
	map(0xfffe, 0xffff).lw8(NAME([this] (offs_t offset, uint8_t data) {
		LOG("%s: CPIO 8089 channel attention, SEL=%d\n", machine().describe_context(), offset);
		m_iop->sel_w(offset);
		m_iop->ca_w(1);
		m_iop->ca_w(0);
	}));
}

// The CPIO's 8089 shares the 8088's bus: its system space is the CPIO's memory
// (its SCP at FFFF6 is in ROM 106182: 8-bit bus, SCB at 2000:0400) and its I/O
// space is the CPIO's ports.
void nrm_state::iop_mem(address_map &map)
{
	map(0x00000, 0xfffff).lrw8(
			NAME([this] (offs_t offset) { return m_maincpu->space(AS_PROGRAM).read_byte(offset); }),
			NAME([this] (offs_t offset, uint8_t data) { m_maincpu->space(AS_PROGRAM).write_byte(offset, data); }));
}

void nrm_state::iop_io(address_map &map)
{
	map(0x0000, 0xffff).lrw8(
			NAME([this] (offs_t offset) {
				uint8_t const data = m_maincpu->space(AS_IO).read_byte(offset);
				if (!machine().side_effects_disabled())
					LOG("%s: CPIO 8089 I/O read %04X -> %02X\n", machine().describe_context(), offset, data);
				return data; }),
			NAME([this] (offs_t offset, uint8_t data) {
				LOG("%s: CPIO 8089 I/O write %04X <- %02X\n", machine().describe_context(), offset, data);
				m_maincpu->space(AS_IO).write_byte(offset, data); }));
}

void nrm_state::spu_mem(address_map &map)
{
	map(0x00000, 0xfffff).rw(FUNC(nrm_state::unmapped_mem_r<SPU>), FUNC(nrm_state::unmapped_mem_w<SPU>));
	map(0xfe000, 0xfffff).rom().region("spu", 0);
}

void nrm_state::spu_io(address_map &map)
{
	map(0x0000, 0xffff).rw(FUNC(nrm_state::spu_unmapped_io_r), FUNC(nrm_state::spu_unmapped_io_w));

	map(0x00d2, 0x00d3).lrw8(NAME([this] () { return fifo_pop(SPU); }),
			NAME([this] (uint8_t data) { fifo_push(SPU, data); })).umask16(0x00ff);
	map(0x00d4, 0x00d5).rw(FUNC(nrm_state::spu_parity_r), FUNC(nrm_state::spu_parity_w)).umask16(0x00ff);
	map(0x00a4, 0x00a5).w(m_comm, FUNC(isbc550_device::wakeup_w)).umask16(0x00ff);
	map(0x00ee, 0x00ef).lw8(NAME([this] (uint8_t data) { fifo_push(CPIO, data); })).umask16(0xff00);
	map(0x2062, 0x2063).lw8(NAME([this] (uint8_t data) { wake215(data); })).umask16(0xff00);   // the SPU runs the file system
	map(0xff00, 0xff03).rw(m_spic[0], FUNC(pic8259_device::read), FUNC(pic8259_device::write)).umask16(0x00ff);
	map(0xff10, 0xff13).rw(m_spic[1], FUNC(pic8259_device::read), FUNC(pic8259_device::write)).umask16(0x00ff);
	map(0xff20, 0xff27).rw(m_spit, FUNC(pit8253_device::read), FUNC(pit8253_device::write)).umask16(0x00ff);
	map(0xff30, 0xff33).rw(m_susart, FUNC(i8251_device::read), FUNC(i8251_device::write)).umask16(0x00ff);
	map(0xff40, 0xff41).rw(FUNC(nrm_state::spu_latch_r), FUNC(nrm_state::spu_latch_w)).umask16(0x00ff);
}


uint8_t nrm_state::mb_r(offs_t offset)
{
	if (offset >= 0x20000 && offset < 0x30000 && m_mb_fault != MB_NO_LOOPBACK)
		return m_cpio_ram[offset - 0x20000];
	if (offset >= 0x40000 && offset < 0x60000)
		return m_spu_ram[offset - 0x40000];
	if ((offset >= 0x30000 && offset < 0x40000) || (offset >= 0x60000 && offset <= m_csu_top))
		return m_csu_ram[offset];
	return unmapped_mem_r<COMM>(offset);
}

void nrm_state::mb_w(offs_t offset, uint8_t data)
{
	if (offset >= 0x20000 && offset < 0x30000 && m_mb_fault != MB_NO_LOOPBACK)
		m_cpio_ram[offset - 0x20000] = data;
	else if (offset >= 0x40000 && offset < 0x60000)
		m_spu_ram[offset - 0x40000] = data;
	else if ((offset >= 0x30000 && offset < 0x40000) || (offset >= 0x60000 && offset <= m_csu_top))
		m_csu_ram[offset] = data;
	else
		unmapped_mem_w<COMM>(offset, data);
}

// Multibus I/O cycles from the comm board (after it writes F4000-F5FFF)
uint8_t nrm_state::mb_io_r(offs_t offset)
{
	if (!machine().side_effects_disabled() && m_io_rd[COMM][offset]++ < LOG_FIRST)
		LOGUNMAPPED("%s: COMM Multibus I/O read %04X\n", machine().describe_context(), offset);
	return 0xff;
}

void nrm_state::mb_io_w(offs_t offset, uint8_t data)
{
	switch (offset)
	{
	case 0x00d2: fifo_push(SPU, data); break;
	case 0x00ef: fifo_push(CPIO, data); break;
	case 0x00a4: m_comm->wakeup_w(data); break;
	case 0x2063: wake215(data); break;
	default:
		if (m_io_wr[COMM][offset]++ < LOG_FIRST)
			LOGUNMAPPED("%s: COMM Multibus I/O write %04X <- %02X\n", machine().describe_context(), offset, data);
		break;
	}
}


//**************************************************************************
//  Unmapped access logging
//**************************************************************************

// Every memory address that reaches here is on the Multibus.  Its data lines
// are active low with pull-ups, so a read nobody answers comes back 00h; the
// real CPIO's empty blocks read back neither the diag ROM's pattern nor FFh.
template <int P> uint8_t nrm_state::unmapped_mem_r(offs_t offset)
{
	if (!machine().side_effects_disabled() && m_mem_unmapped[P]++ < 64)
		LOGUNMAPPED("%s: %s unmapped memory read %05X\n", machine().describe_context(), PNAME[P], offset);
	return 0x00;
}

template <int P> void nrm_state::unmapped_mem_w(offs_t offset, uint8_t data)
{
	if (m_mem_unmapped[P]++ < 64)
		LOGUNMAPPED("%s: %s unmapped memory write %05X <- %02X\n", machine().describe_context(), PNAME[P], offset, data);
}

uint8_t nrm_state::cpio_unmapped_io_r(offs_t offset)
{
	if (!machine().side_effects_disabled() && m_io_rd[CPIO][offset]++ < LOG_FIRST)
		LOGUNMAPPED("%s: CPIO unmapped I/O read %04X\n", machine().describe_context(), offset);
	// Below FFE0 the port is on the Multibus, and an empty one reads 00h (see
	// spu_unmapped_io_r).  The power-up test probes for an iSBC 206 at 68h and
	// reports it installed if it reads FFh.
	return (offset >= 0xffe0) ? 0xff : 0x00;
}

void nrm_state::cpio_unmapped_io_w(offs_t offset, uint8_t data)
{
	if (m_io_wr[CPIO][offset]++ < LOG_FIRST)
		LOGUNMAPPED("%s: CPIO unmapped I/O write %04X <- %02X\n", machine().describe_context(), offset, data);
}

uint16_t nrm_state::spu_unmapped_io_r(offs_t offset, uint16_t mem_mask)
{
	offs_t const port = offset * 2 + (ACCESSING_BITS_0_7 ? 0 : 1);
	if (!machine().side_effects_disabled() && m_io_rd[SPU][port]++ < LOG_FIRST)
		LOGUNMAPPED("%s: SPU unmapped I/O read %04X (mask %04X)\n", machine().describe_context(), port, mem_mask);
	// An empty Multibus port reads 00h: the data lines are active low with
	// pull-ups.  The SPU's iNDX probes for an HD-5440 controller at 68h and
	// reports "INVALID HD5440 CONTROLLER AT I/O PORT 68H" if it reads FFh;
	// the real NRM prints nothing there.
	return 0x0000;
}

void nrm_state::spu_unmapped_io_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	offs_t const port = offset * 2 + (ACCESSING_BITS_0_7 ? 0 : 1);
	if (m_io_wr[SPU][port]++ < LOG_FIRST)
		LOGUNMAPPED("%s: SPU unmapped I/O write %04X <- %04X (mask %04X)\n", machine().describe_context(), port, data, mem_mask);
}


//**************************************************************************
//  CPIO handlers
//**************************************************************************

// CSU 8741 (U190, 104674-001), undumped.  Modelled on what the real one
// answered on a bus analyzer, the same model that passes the power-up test on
// the real NRM with the CSU pulled.  Status and command at 60h, result and
// parameters at 61h.
//   status: bit 0 low = a result waiting; bit 1 high = it takes a byte; bit 2
//     high = ready for a command (no parameters owed); bit 3 low = the last
//     byte written was a command; bits 4-7 high.  Idle FFh, F3h after 88h,
//     FBh after each parameter.
//   00h drops the parameters owed and the result.  0Dh gives result 08h, the
//   power-up test's PASSED.  88h takes five parameters (megabyte, first bus
//   page, count, 0 map / 1 unmap, first physical page): the boot ROM's map
//   change.  This model's map is fixed, so 88h is logged and not applied.
//   The result port reads FFh until a result is given, then the last one.
uint8_t nrm_state::csu_r(offs_t offset)
{
	uint8_t data;
	if (offset)
	{
		data = m_csu_result;
		if (!machine().side_effects_disabled())
			m_csu_obf = false;
	}
	else
	{
		data = 0xf0 | (m_csu_last_cmd ? 0 : 0x08) | (m_csu_owed ? 0 : 0x04) | 0x02 | (m_csu_obf ? 0 : 0x01);
	}
	if (!machine().side_effects_disabled() && m_io_rd[CPIO][0x60 + offset]++ < LOG_FIRST)
		LOGCSU("%s: CSU %s read -> %02X\n", machine().describe_context(), offset ? "result" : "status", data);
	return data;
}

void nrm_state::csu_w(offs_t offset, uint8_t data)
{
	if (m_io_wr[CPIO][0x60 + offset]++ < LOG_FIRST)
		LOGCSU("%s: CSU %s write <- %02X\n", machine().describe_context(), offset ? "parameter" : "command", data);
	m_csu_last_cmd = !offset;
	if (!offset)
	{
		m_csu_cmd = data;
		m_csu_owed = 0;
		switch (data)
		{
		case 0x00: m_csu_obf = false; break;
		case 0x0d: m_csu_result = 0x08; m_csu_obf = true; break;
		case 0x88: m_csu_owed = 5; break;
		default: break;
		}
	}
	else if (m_csu_owed)
	{
		m_csu_par[5 - m_csu_owed] = data;
		if (!--m_csu_owed && m_csu_cmd == 0x88)
			LOGCSU("CSU map change: megabyte %02X, bus pages %02X-%02X %s, physical page %02X (not applied)\n",
					m_csu_par[0], m_csu_par[1], (m_csu_par[1] + m_csu_par[2] - 1) & 0xff,
					(m_csu_par[3] & 1) ? "unmapped" : "mapped", m_csu_par[4]);
	}
}

void nrm_state::latch_w(uint8_t data)
{
	m_latch->write_bit(data & 7, BIT(data, 3));
}

// FD MOTOR CNTL high pulls MOTOR ON/ low through a 74S38 (U67).
void nrm_state::fd_motor_w(int state)
{
	if (floppy_image_device *floppy = m_floppy->get_device())
		floppy->mon_w(state ? 0 : 1);
}

uint8_t nrm_state::cpio_slave_ack(offs_t offset)
{
	if (offset == 6)
		return m_pic[1]->acknowledge();
	if (offset == 7)
		return m_pic[2]->acknowledge();
	return 0x00;
}


//**************************************************************************
//  Doorbell FIFOs
//**************************************************************************

// The SPU's interrupt is "FIFO not empty": iNDX pops every ring at 00D2.
// The CPIO's is a request latch.  OS88 drains FFFC once at start-up and never
// reads it again; its level-14 task acknowledges with OUT 0EFh and then scans
// every request slot.  With "not empty" the line would stay high once a ring
// was left in the FIFO, and the edge-triggered FFE2 would see no more rings:
// OS88 then only notices requests on the task's 100-tick (5 s) timeout.
void nrm_state::fifo_irq(int which)
{
	if (which == SPU)
		m_spic[0]->ir5_w(m_fifo_count[SPU] != 0);
	else
		m_pic[1]->ir6_w(m_cpio_bell);
}

void nrm_state::fifo_push(int which, uint8_t data)
{
	LOGFIFO("%s: ring %s <- %X (%u queued)\n", machine().describe_context(), PNAME[which], data & 0x0f, m_fifo_count[which]);
	if (m_fifo_count[which] < 16)
		m_fifo[which][m_fifo_count[which]++] = data & 0x0f;
	if (which == CPIO)
		m_cpio_bell = true;
	fifo_irq(which);
}

void nrm_state::cpio_bell_ack()
{
	LOGFIFO("%s: CPIO acknowledges its doorbell (%u queued)\n", machine().describe_context(), m_fifo_count[CPIO]);
	m_cpio_bell = false;
	fifo_irq(CPIO);
}

uint8_t nrm_state::fifo_pop(int which)
{
	if (machine().side_effects_disabled())
		return m_fifo_count[which] ? m_fifo[which][0] : 0xff;
	if (!m_fifo_count[which])
		return 0xff;   // empty: unknown on the real board
	uint8_t const data = m_fifo[which][0];
	std::copy_n(&m_fifo[which][1], --m_fifo_count[which], &m_fifo[which][0]);
	LOGFIFO("%s: %s doorbell -> %X (%u left)\n", machine().describe_context(), PNAME[which], data, m_fifo_count[which]);
	fifo_irq(which);
	return data;
}


//**************************************************************************
//  SPU handlers
//**************************************************************************

// SPU local RAM as the SPU sees it (00000-1FFFF).  With FF40 = E0 a write
// leaves the data unchanged and forces bad parity: self-test 5 checks the
// data, test 6 checks 00D4 bit 0 after a read, test 7 expects IR7.
uint16_t nrm_state::spu_ram_r(offs_t offset, uint16_t mem_mask)
{
	offs_t const a = offset * 2;
	if (!machine().side_effects_disabled() &&
			((ACCESSING_BITS_0_7 && m_spu_bad[a]) || (ACCESSING_BITS_8_15 && m_spu_bad[a + 1])))
		spu_parity_error(true);
	return m_spu_ram[a] | (m_spu_ram[a + 1] << 8);
}

void nrm_state::spu_ram_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	offs_t const a = offset * 2;
	for (int i = 0; i < 2; i++)
	{
		if (!(mem_mask & (0xff << (i * 8))))
			continue;
		uint8_t const b = data >> (i * 8);
		if (m_spu_parity_only)
			m_spu_bad[a + i] = 1;   // data unchanged, parity forced bad (self-tests 5-7)
		else
		{
			m_spu_ram[a + i] = b;
			m_spu_bad[a + i] = 0;
		}
	}
}

void nrm_state::spu_parity_error(bool state)
{
	if (state != m_spu_parity_err)
		LOGSPU("%s: SPU parity error %s\n", machine().describe_context(), state ? "set" : "cleared");
	m_spu_parity_err = state;
	m_spic[0]->ir7_w(state);
}

uint8_t nrm_state::spu_latch_r()
{
	if (!machine().side_effects_disabled())
		spu_parity_error(false);
	return 0x00;
}

void nrm_state::spu_latch_w(uint8_t data)
{
	m_spu_parity_only = BIT(data, 6);
}

uint8_t nrm_state::spu_parity_r()
{
	return m_spu_parity_err ? 0x01 : 0x00;   // bit 0 = parity error
}

void nrm_state::spu_parity_w(uint8_t data)
{
	spu_parity_error(false);
}

uint8_t nrm_state::spu_slave_ack(offs_t offset)
{
	if (offset == 6)
		return m_spic[1]->acknowledge();
	return 0x00;
}


//**************************************************************************
//  Machine
//**************************************************************************

void nrm_state::log_summary()
{
	for (int p = 0; p < 3; p++)
	{
		logerror("---- %s unmapped I/O summary (port: reads/writes) ----\n", PNAME[p]);
		for (unsigned port = 0; port < 0x10000; port++)
			if (m_io_rd[p][port] || m_io_wr[p][port])
				logerror("  %04X: %u/%u\n", port, m_io_rd[p][port], m_io_wr[p][port]);
		logerror("  unmapped memory accesses: %u\n", m_mem_unmapped[p]);
	}
}

// Multibus memory as the CPIO and the SPU see it, rebuilt at every reset from
// the CONFIG switches: the CSU's size, and an optional fault for trying out
// the firmware and the CPIO diagnostic ROM (software/cpio-diag) on a broken bus.
// The comm board and the 215B reach the same memory through mb_r/mb_w and the
// CPIO's address space.
void nrm_state::install_multibus()
{
	static constexpr offs_t tops[4] = { 0x7ffff, 0x9ffff, 0xdffff, CSU_MAX };
	m_csu_top = tops[(m_config->read() >> 1) & 3];
	m_mb_fault = (m_config->read() >> 3) & 3;
	m_cpio_hung = false;

	address_space &cpio = m_maincpu->space(AS_PROGRAM);
	address_space &spu = m_spu->space(AS_PROGRAM);
	cpio.install_readwrite_handler(0x10000, 0xf7fff,
			read8sm_delegate(*this, NAME([this] (offs_t offset) { return unmapped_mem_r<CPIO>(0x10000 + offset); })),
			write8sm_delegate(*this, NAME([this] (offs_t offset, uint8_t data) { unmapped_mem_w<CPIO>(0x10000 + offset, data); })));
	spu.install_readwrite_handler(0x20000, 0xfdfff,
			read8sm_delegate(*this, NAME([this] (offs_t offset) { return unmapped_mem_r<SPU>(0x20000 + offset); })),
			write8sm_delegate(*this, NAME([this] (offs_t offset, uint8_t data) { unmapped_mem_w<SPU>(0x20000 + offset, data); })));
	for (address_space *space : { &cpio, &spu })
	{
		if (m_mb_fault != MB_NO_LOOPBACK)
			space->install_ram(0x20000, 0x2ffff, m_cpio_ram.get());   // the CPIO's dual-ported RAM
		space->install_ram(0x30000, 0x3ffff, &m_csu_ram[0x30000]);
		space->install_ram(0x40000, 0x5ffff, m_spu_ram.get());         // the SPU's dual-ported RAM
		space->install_ram(0x60000, m_csu_top, &m_csu_ram[0x60000]);
	}
	if (m_mb_fault == MB_CPIO_HANGS)
		cpio.install_readwrite_handler(0x10000, 0xf7fff,
				read8sm_delegate(*this, FUNC(nrm_state::bus_hang_r)), write8sm_delegate(*this, FUNC(nrm_state::bus_hang_w)));

	static char const *const FAULTS[4] = { "none", "CPIO RAM missing from 20000-2FFFF", "CPIO hangs on Multibus memory", "none" };
	logerror("Multibus: CSU 30000-3FFFF and 60000-%05X; fault: %s\n", m_csu_top, FAULTS[m_mb_fault]);
}

// A Multibus cycle nobody acknowledges (no XACK) stalls the CPIO for good
uint8_t nrm_state::bus_hang_r(offs_t offset)
{
	if (!machine().side_effects_disabled())
		bus_hang(0x10000 + offset);
	return 0xff;
}

void nrm_state::bus_hang_w(offs_t offset, uint8_t data)
{
	bus_hang(0x10000 + offset);
}

void nrm_state::bus_hang(offs_t address)
{
	if (m_cpio_hung)
		return;
	m_cpio_hung = true;
	logerror("%s: Multibus access to %05X never acknowledged: the CPIO hangs (Multibus fault switch)\n", machine().describe_context(), address);
	m_maincpu->set_input_line(INPUT_LINE_HALT, ASSERT_LINE);
}

void nrm_state::machine_start()
{
	m_cpio_ram = std::make_unique<uint8_t[]>(0x10000);
	m_spu_ram = std::make_unique<uint8_t[]>(0x20000);
	m_csu_ram = std::make_unique<uint8_t[]>(CSU_MAX + 1);
	save_pointer(NAME(m_cpio_ram), 0x10000);
	save_pointer(NAME(m_spu_ram), 0x20000);
	save_pointer(NAME(m_csu_ram), CSU_MAX + 1);
	save_item(NAME(m_fifo));
	save_item(NAME(m_spu_parity_only));
	save_item(NAME(m_spu_parity_err));
	save_item(NAME(m_fifo_count));
	save_item(NAME(m_cpio_bell));
	save_item(NAME(m_csu_cmd));
	save_item(NAME(m_csu_owed));
	save_item(NAME(m_csu_par));
	save_item(NAME(m_csu_result));
	save_item(NAME(m_csu_obf));
	save_item(NAME(m_csu_last_cmd));

	// local RAM; the Multibus windows are installed at reset (install_multibus)
	m_maincpu->space(AS_PROGRAM).install_ram(0x00000, 0x0ffff, m_cpio_ram.get());
	m_spu_bad = std::make_unique<uint8_t[]>(0x20000);
	m_spu->space(AS_PROGRAM).install_readwrite_handler(0x00000, 0x1ffff,
			read16s_delegate(*this, FUNC(nrm_state::spu_ram_r)), write16s_delegate(*this, FUNC(nrm_state::spu_ram_w)));

	for (int p = 0; p < 3; p++)
	{
		m_io_rd[p] = std::make_unique<uint32_t[]>(0x10000);
		m_io_wr[p] = std::make_unique<uint32_t[]>(0x10000);
	}

	machine().add_notifier(MACHINE_NOTIFY_EXIT, machine_notify_delegate(&nrm_state::log_summary, this));
}

void nrm_state::machine_reset()
{
	m_maincpu->set_input_line(INPUT_LINE_HALT, CLEAR_LINE);
	install_multibus();


	m_fifo_count[CPIO] = m_fifo_count[SPU] = 0;
	m_csu_cmd = 0;
	m_csu_owed = 0;
	m_csu_result = 0xff;
	m_csu_obf = false;
	m_csu_last_cmd = false;
	m_cpio_bell = false;
	fifo_irq(CPIO);
	fifo_irq(SPU);

	m_usart->write_cts(0);
	m_usart->write_dsr(1);      // DSR off: DSR on makes the power-up test wait for Intel's factory tester
	m_spu_parity_only = false;
	m_spu_parity_err = false;
	m_susart->write_cts(0);
	m_susart->write_dsr(1);
}


//**************************************************************************
//  Inputs
//**************************************************************************

static INPUT_PORTS_START( nrm )
	// System Configuration Switches, read at FFEC.  Switch n+1 drives bit n
	// and ON (up) reads 1; settings per Series IV Installation & Checkout
	// (121757-005) Table 3-1, names per the boot ROM.  The real NRM was found
	// set to 40h (floppy); 60h boots its Priam.
	PORT_START("S2")
	PORT_DIPNAME( 0x01, 0x00, "CRT scan (Series IV only)" ) PORT_DIPLOCATION("S2:!1")
	PORT_DIPSETTING(    0x00, "50 Hz" )
	PORT_DIPSETTING(    0x01, "60 Hz" )
	PORT_DIPNAME( 0x02, 0x00, "Reserved" )                  PORT_DIPLOCATION("S2:!2")
	PORT_DIPSETTING(    0x00, DEF_STR( Off ) )
	PORT_DIPSETTING(    0x02, DEF_STR( On ) )
	PORT_DIPNAME( 0x0c, 0x00, "Drive unit" )                PORT_DIPLOCATION("S2:!3,!4")
	PORT_DIPSETTING(    0x00, "0" )
	PORT_DIPSETTING(    0x08, "1" )
	PORT_DIPSETTING(    0x04, "2" )
	PORT_DIPSETTING(    0x0c, "3" )
	PORT_DIPNAME( 0x70, 0x60, "Boot device" )               PORT_DIPLOCATION("S2:!5,!6,!7")
	PORT_DIPSETTING(    0x00, "Mon88 (skip power-up test, CPIO monitor)" )
	PORT_DIPSETTING(    0x40, "Mini-floppy (integral floppy)" )
	PORT_DIPSETTING(    0x20, "HD-5440 (740 hard disk)" )
	PORT_DIPSETTING(    0x60, "Wini_P35 (external chassis: the Priam)" )
	PORT_DIPSETTING(    0x10, "Wini_F84 (reserved in Table 3-1)" )
	PORT_DIPSETTING(    0x50, "Wini_M10 (integral Winchester)" )
	PORT_DIPNAME( 0x80, 0x00, "Network boot" )              PORT_DIPLOCATION("S2:!8")
	PORT_DIPSETTING(    0x00, DEF_STR( Off ) )
	PORT_DIPSETTING(    0x80, DEF_STR( On ) )

	PORT_START("CONFIG")
	PORT_CONFNAME( 0x06, 0x04, "CSU memory (besides 30000-3FFFF)" )
	PORT_CONFSETTING(    0x00, "60000-7FFFF" )
	PORT_CONFSETTING(    0x02, "60000-9FFFF" )
	PORT_CONFSETTING(    0x04, "60000-DFFFF (the real board's 512 KB)" )
	PORT_CONFSETTING(    0x06, "60000-EFFFF" )
	PORT_CONFNAME( 0x18, 0x00, "Multibus fault" )
	PORT_CONFSETTING(    0x00, "None" )
	PORT_CONFSETTING(    0x08, "CPIO RAM missing from 20000-2FFFF" )
	PORT_CONFSETTING(    0x10, "CPIO hangs on Multibus memory" )
INPUT_PORTS_END

static void nrm_floppies(device_slot_interface &device)
{
	// Shugart SA-460: double-sided, 80 tracks (96 tpi), 300 rpm.  Series IV
	// disks are 8 x 512-byte MFM sectors, with 15 x 128-byte FM sectors on
	// cylinder 0 side 0.
	device.option_add("525qd", FLOPPY_525_QD);
}

// The console is a TeleVideo 950 as far as OS88 is concerned (see nrm_term.cpp)
static void nrm_console_devices(device_slot_interface &device)
{
	default_rs232_devices(device);
	device.option_add("tvi950", NRM_TVI950);
}

static DEVICE_INPUT_DEFAULTS_START( terminal )
	DEVICE_INPUT_DEFAULTS( "RS232_TXBAUD", 0xff, RS232_BAUD_2400 )
	DEVICE_INPUT_DEFAULTS( "RS232_RXBAUD", 0xff, RS232_BAUD_2400 )
	DEVICE_INPUT_DEFAULTS( "RS232_DATABITS", 0xff, RS232_DATABITS_8 )
	DEVICE_INPUT_DEFAULTS( "RS232_PARITY", 0xff, RS232_PARITY_NONE )
	DEVICE_INPUT_DEFAULTS( "RS232_STOPBITS", 0xff, RS232_STOPBITS_1 )
DEVICE_INPUT_DEFAULTS_END


void nrm_state::nrm(machine_config &config)
{
	// CPIO
	I8088(config, m_maincpu, 20_MHz_XTAL / 4);
	m_maincpu->set_addrmap(AS_PROGRAM, &nrm_state::cpio_mem);
	m_maincpu->set_addrmap(AS_IO, &nrm_state::cpio_io);
	m_maincpu->set_irq_acknowledge_callback(m_pic[0], FUNC(pic8259_device::inta_cb));

	PIC8259(config, m_pic[0]);
	m_pic[0]->out_int_callback().set_inputline(m_maincpu, 0);
	m_pic[0]->in_sp_callback().set_constant(1);
	m_pic[0]->read_slave_ack_callback().set(FUNC(nrm_state::cpio_slave_ack));

	PIC8259(config, m_pic[1]);
	m_pic[1]->out_int_callback().set(m_pic[0], FUNC(pic8259_device::ir6_w));
	m_pic[1]->in_sp_callback().set_constant(0);

	PIC8259(config, m_pic[2]);
	m_pic[2]->out_int_callback().set(m_pic[0], FUNC(pic8259_device::ir7_w));
	m_pic[2]->in_sp_callback().set_constant(0);

	// 1.2288 MHz: the clock that makes the power-up test's factory-mode
	// divisors land on 9600/1200/300, confirmed on the real machine (the
	// diagnostic ROM's divisor-20h banner is the one readable at 2400 baud).
	PIT8253(config, m_pit);
	m_pit->set_clk<0>(1.2288_MHz_XTAL);
	m_pit->set_clk<1>(1.2288_MHz_XTAL);
	m_pit->set_clk<2>(1.2288_MHz_XTAL);
	m_pit->out_handler<0>().set(m_usart, FUNC(i8251_device::write_txc));
	m_pit->out_handler<0>().append(m_usart, FUNC(i8251_device::write_rxc));
	// System tick: OS88 treats vector 38h (master IR0) as the clock.  Its handler EOIs
	// the master and reloads counter 2 in mode 0 with EF5Eh (~50 ms); see 2122:0F90.
	m_pit->out_handler<2>().set(m_pic[0], FUNC(pic8259_device::ir0_w));

	I8251(config, m_usart, 20_MHz_XTAL / 4);
	// Console receive interrupt, OS88 level 11 (FFE2 IR3).  Output is polled
	// (OS88 2122+1124: spin on TxRDY, then sleep).
	m_usart->rxrdy_handler().set(m_pic[1], FUNC(pic8259_device::ir3_w));
	m_usart->txd_handler().set("rs232", FUNC(rs232_port_device::write_txd));
	m_usart->dtr_handler().set("rs232", FUNC(rs232_port_device::write_dtr));
	m_usart->rts_handler().set("rs232", FUNC(rs232_port_device::write_rts));

	rs232_port_device &rs232(RS232_PORT(config, "rs232", nrm_console_devices, "tvi950"));
	rs232.rxd_handler().set(m_usart, FUNC(i8251_device::write_rxd));
	rs232.set_option_device_input_defaults("tvi950", DEVICE_INPUT_DEFAULTS_NAME(terminal));
	rs232.set_option_device_input_defaults("terminal", DEVICE_INPUT_DEFAULTS_NAME(terminal));
	rs232.set_option_device_input_defaults("null_modem", DEVICE_INPUT_DEFAULTS_NAME(terminal));

	// The CPIO's two 8741 UPIs.  Their clock is not known; 5 MHz.  U95's T0
	// waits for display retrace (commands 0F and character output); until
	// the CRT side is modelled it gets a 60 Hz square wave.
	I8741A(config, m_u95, 20_MHz_XTAL / 4);
	m_u95->t0_in_cb().set([this] () { return int(machine().time().as_ticks(120) & 1); });
	I8741A(config, m_u143, 20_MHz_XTAL / 4);

	LS259(config, m_latch);
	m_latch->q_out_cb<0>().set_output("cpio_led").invert();
	m_latch->q_out_cb<5>().set(m_fdc, FUNC(i8272a_device::reset_w));
	m_latch->q_out_cb<7>().set(FUNC(nrm_state::fd_motor_w));

	// 8089 I/O processor (D8089, 104113-051).  OS88 initialises it with
	// channel attention on port FFFF.  SINTR lines not known yet.
	I8089(config, m_iop, 20_MHz_XTAL / 4);
	m_iop->set_addrmap(AS_PROGRAM, &nrm_state::iop_mem);
	m_iop->set_addrmap(AS_IO, &nrm_state::iop_io);
	m_iop->set_data_width(8);

	// 8272 floppy controller (U177) for the NRM's 5.25" drive ("Mini-floppy
	// dr").  Its interrupt is master IR2: the boot ROM polls IRR bit 2.  The
	// boot ROM's channel program (106184 offset 1E8F) runs on 8089 channel 1
	// and ends a transfer on byte count or on EXT1; the 8272's interrupt
	// driving EXT1 is inferred.  READY/ from the drive reaches RDY through a
	// 220-ohm pull-up and a 7414, so the 8272 polls the drive.  On the real
	// NRM it polls every 2.05 ms, i.e. a 4 MHz clock.
	I8272A(config, m_fdc, 8_MHz_XTAL / 2, true);
	m_fdc->intrq_wr_callback().set(m_pic[0], FUNC(pic8259_device::ir2_w));
	m_fdc->intrq_wr_callback().append(m_iop, FUNC(i8089_device::ext1_w));
	m_fdc->drq_wr_callback().set(m_iop, FUNC(i8089_device::drq1_w));
	FLOPPY_CONNECTOR(config, "fdc:0", nrm_floppies, "525qd", floppy_image_device::default_pc_floppy_formats);

	// iSBC 215B.  The SPU's iNDX drives it and waits on its interrupt at level
	// 10 (DS 5FDA:00A7 in the SPU program), i.e. IR2 of the SPU's slave PIC, so
	// the 215's W19 is presumably wired for Multibus INT2.
	ISBC_215B(config, m_isbc215, 0, 0x2063, m_maincpu);
	m_isbc215->irq_callback().set(m_spic[1], FUNC(pic8259_device::ir2_w));

	// SPU.  The 8086's clock is not known; 5 MHz.
	I8086(config, m_spu, 15_MHz_XTAL / 3);
	m_spu->set_addrmap(AS_PROGRAM, &nrm_state::spu_mem);
	m_spu->set_addrmap(AS_IO, &nrm_state::spu_io);
	m_spu->set_irq_acknowledge_callback(m_spic[0], FUNC(pic8259_device::inta_cb));

	PIC8259(config, m_spic[0]);
	m_spic[0]->out_int_callback().set_inputline(m_spu, 0);
	m_spic[0]->in_sp_callback().set_constant(1);
	m_spic[0]->read_slave_ack_callback().set(FUNC(nrm_state::spu_slave_ack));

	PIC8259(config, m_spic[1]);
	m_spic[1]->out_int_callback().set(m_spic[0], FUNC(pic8259_device::ir6_w));
	m_spic[1]->in_sp_callback().set_constant(0);

	PIT8253(config, m_spit);   // clocks assumed equal to the CPIO's
	m_spit->set_clk<0>(1.2288_MHz_XTAL);
	m_spit->set_clk<1>(1.2288_MHz_XTAL);
	m_spit->set_clk<2>(1.2288_MHz_XTAL);
	m_spit->out_handler<0>().set(m_spic[0], FUNC(pic8259_device::ir2_w));
	m_spit->out_handler<1>().set(m_spic[0], FUNC(pic8259_device::ir3_w));

	I8251(config, m_susart, 15_MHz_XTAL / 3);
	m_susart->txd_handler().set("spu_rs232", FUNC(rs232_port_device::write_txd));
	m_susart->dtr_handler().set("spu_rs232", FUNC(rs232_port_device::write_dtr));
	m_susart->rts_handler().set("spu_rs232", FUNC(rs232_port_device::write_rts));
	m_susart->txrdy_handler().set(m_spic[0], FUNC(pic8259_device::ir1_w));

	clock_device &spu_baud(CLOCK(config, "spu_baud", 2400 * 16));   // baud source unknown
	spu_baud.signal_handler().set(m_susart, FUNC(i8251_device::write_txc));
	spu_baud.signal_handler().append(m_susart, FUNC(i8251_device::write_rxc));

	// Rear port 4.  The SPU ROM leaves it at RTS on, DTR off, transmitter off
	// (as measured on the real machine); nothing writes it during an iNDX boot.
	rs232_port_device &spu_rs232(RS232_PORT(config, "spu_rs232", default_rs232_devices, nullptr));
	spu_rs232.rxd_handler().set(m_susart, FUNC(i8251_device::write_rxd));

	// Ethernet comm board (iSBC 550 processor + SerDes boards), board ID 2:
	// command block at 2041:0000, rung at Multibus I/O 00A4.  Its system
	// interrupt level (switch S1) is not known yet.
	ISBC550(config, m_comm);
	m_comm->set_board_id(2);
	// The NRM's Ethernet address as sysgened: first host in /SYSTEM/COMM3.X01
	// and host 01 in /SYSTEM/commidos.  The SerDes address PROM wasn't read;
	// with any other address iNDX reports "NRM HOST ID MISMATCHES SYSGENED VALUE".
	static constexpr uint8_t nrm_station[6] = { 0x00, 0xaa, 0x00, 0x00, 0x03, 0x98 };
	m_comm->set_station_address(nrm_station);
	m_comm->mb_mem_r().set(FUNC(nrm_state::mb_r));
	m_comm->mb_mem_w().set(FUNC(nrm_state::mb_w));
	m_comm->mb_io_r().set(FUNC(nrm_state::mb_io_r));
	m_comm->mb_io_w().set(FUNC(nrm_state::mb_io_w));
	m_comm->mb_int().set([this] (int state) { LOG("comm board system interrupt %d\n", state); });
}

// The same NRM with the command-level 215 (isbc215_cmd.cpp) in place of the
// 215B, the model for the Multibus-FPGA card's solid-state 215.  The disk
// image is the same.
void nrm_state::nrmc(machine_config &config)
{
	nrm(config);
	config.device_remove("isbc215");
	ISBC215_CMD(config, m_isbc215c, 0, 0x2063, m_maincpu, AS_PROGRAM);
	m_isbc215c->irq_callback().set(m_spic[1], FUNC(pic8259_device::ir2_w));
}


//**************************************************************************
//  ROMs
//**************************************************************************

#define rom_nrmc rom_nrm

ROM_START( nrm )
	ROM_REGION( 0x8000, "cpio", 0 )
	ROM_LOAD( "106184-001.bin", 0x0000, 0x2000, CRC(2c3f9d1d) SHA1(38cb32729db79abefefa7e018be0011222cb5177) )  // U69 NRM Boot V2.0
	ROM_LOAD( "106183-003.bin", 0x2000, 0x2000, CRC(a4e24cc5) SHA1(3cc59870861e6bd6c099bb3ba840b3a18f576da6) )  // U68 NRM Powerup Test V2.2
	ROM_LOAD( "106181-001.bin", 0x4000, 0x2000, CRC(75248682) SHA1(63d22b5fb10b7622eb1700d69a0755d839dbac90) )  // U50 NDS-II NRM CPIO Monitor V2.0
	ROM_LOAD( "106182-001.bin", 0x6000, 0x2000, CRC(2fd375cf) SHA1(f574ea97bc7e86cecf9c5241c9f7b9679dc60504) )  // U110 reset stub

	ROM_REGION( 0x400, "u95", 0 )   // 8741 CRT UPI, Series IV dump (sums to A7h, not 0)
	ROM_LOAD( "106122-001.bin", 0x000, 0x400, CRC(da127bd9) SHA1(ef40a3966900c5e82dac7b6326a993f47766b571) )

	ROM_REGION( 0x400, "u143", 0 )  // 8741 "SIV/NRM CPIO", Series IV dump
	ROM_LOAD( "104606-001.bin", 0x000, 0x400, CRC(98e18ebb) SHA1(669f081bd3fb2514e4e56b8ac5c43c8b8382b785) )

	ROM_REGION( 0x1000, "chargen", 0 )  // 8275 character generator, not used yet
	ROM_LOAD( "104607-002.bin", 0x0000, 0x1000, CRC(8d72b83b) SHA1(b95886217074cd33d3e6939940e13db3ddd41bc1) )

	ROM_REGION16_LE( 0x2000, "spu", 0 )  // SPU Boot/Powerup V2.0 at FE000
	ROM_LOAD16_BYTE( "106133-001.bin", 0x0000, 0x1000, CRC(ddbe2633) SHA1(33d13ab8f75188bc4149b0163a88dab8f3e00045) )
	ROM_LOAD16_BYTE( "106132-001.bin", 0x0001, 0x1000, CRC(fc8e6df8) SHA1(7525905cd2a7eeb427f1472f42012de422785243) )
ROM_END

} // anonymous namespace


//    YEAR  NAME  PARENT  COMPAT  MACHINE  INPUT  CLASS      INIT        COMPANY  FULLNAME                            FLAGS
COMP( 1982, nrm,  0,      0,      nrm,     nrm,   nrm_state, empty_init, "Intel", "NDS-II Network Resource Manager", MACHINE_NOT_WORKING | MACHINE_NO_SOUND_HW )
COMP( 1982, nrmc, nrm,    0,      nrmc,    nrm,   nrm_state, empty_init, "Intel", "NDS-II Network Resource Manager (command-level iSBC 215)", MACHINE_NOT_WORKING | MACHINE_NO_SOUND_HW )
