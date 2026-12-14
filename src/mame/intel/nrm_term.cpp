// license:BSD-3-Clause
// copyright-holders:Jeff Flitton
/*
    NRM console terminal: MAME's generic serial terminal with the TeleVideo 950
    command set that OS88 drives the console with.

    OS88's console driver is table-driven (5-byte entries at DS:0604 of its
    data segment, 268F in a running system).  The table it ships with:

        cursor up/down/left/right   ^K  ^J  ^H  ^L
        home                        ^^
        carriage return             ^M
        clear to end of screen      ESC Y
        clear to end of line        ESC T
        insert line                 ESC E
        delete line                 ESC R
        cursor address              ESC - page row+20h col+20h   (page '0')
        video attribute             ESC G n

    ^L moves the cursor right here; the generic terminal would clear the
    screen.  The TVI 950's attributes are embedded: each one takes a character
    position, shown as a space.  They are not rendered (the generic terminal
    has no attribute plane), but they do take their position, so text after
    them lands where OS88 expects.

    A few other common TeleVideo commands are handled too (clear screen,
    ESC = row col, character insert/delete); anything else is logged.
*/

#include "emu.h"
#include "nrm_term.h"

#include "machine/terminal.h"


namespace {

class nrm_tvi950_device : public generic_terminal_device,
	public device_buffered_serial_interface<16U>,
	public device_rs232_port_interface
{
public:
	nrm_tvi950_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

	virtual void input_txd(int state) override { device_buffered_serial_interface::rx_w(state); }

	void update_serial(int state);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void term_write(uint8_t data) override;
	virtual void tra_callback() override;
	virtual void send_key(uint8_t code) override;

private:
	virtual void received_byte(uint8_t byte) override;

	void escape(uint8_t cmd);
	void escape_done();
	void cursor_down();
	void clear_span(unsigned from, unsigned to);   // buffer offsets, to exclusive
	uint8_t *row(unsigned y) { return &m_buffer[y * m_width]; }

	required_ioport m_rs232_txbaud;
	required_ioport m_rs232_rxbaud;
	required_ioport m_rs232_databits;
	required_ioport m_rs232_parity;
	required_ioport m_rs232_stopbits;

	enum : uint8_t { ST_NORMAL, ST_ESC, ST_PARAMS, ST_STATUS };
	uint8_t m_state = ST_NORMAL;
	uint8_t m_cmd = 0;          // escape command waiting for parameters
	uint8_t m_need = 0;         // how many parameters it takes
	uint8_t m_have = 0;
	uint8_t m_param[3] = { };
};

nrm_tvi950_device::nrm_tvi950_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: generic_terminal_device(mconfig, NRM_TVI950, tag, owner, clock, TERMINAL_WIDTH, TERMINAL_HEIGHT)
	, device_buffered_serial_interface(mconfig, *this)
	, device_rs232_port_interface(mconfig, *this)
	, m_rs232_txbaud(*this, "RS232_TXBAUD")
	, m_rs232_rxbaud(*this, "RS232_RXBAUD")
	, m_rs232_databits(*this, "RS232_DATABITS")
	, m_rs232_parity(*this, "RS232_PARITY")
	, m_rs232_stopbits(*this, "RS232_STOPBITS")
{
}

static INPUT_PORTS_START(nrm_tvi950)
	PORT_INCLUDE(generic_terminal)

	PORT_RS232_BAUD("RS232_TXBAUD", RS232_BAUD_9600, "TX Baud", nrm_tvi950_device, update_serial)
	PORT_RS232_BAUD("RS232_RXBAUD", RS232_BAUD_9600, "RX Baud", nrm_tvi950_device, update_serial)
	PORT_RS232_DATABITS("RS232_DATABITS", RS232_DATABITS_8, "Data Bits", nrm_tvi950_device, update_serial)
	PORT_RS232_PARITY("RS232_PARITY", RS232_PARITY_NONE, "Parity", nrm_tvi950_device, update_serial)
	PORT_RS232_STOPBITS("RS232_STOPBITS", RS232_STOPBITS_1, "Stop Bits", nrm_tvi950_device, update_serial)
INPUT_PORTS_END

ioport_constructor nrm_tvi950_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(nrm_tvi950);
}

void nrm_tvi950_device::update_serial(int state)
{
	clear_fifo();

	set_data_frame(1, convert_databits(m_rs232_databits->read()),
			convert_parity(m_rs232_parity->read()), convert_stopbits(m_rs232_stopbits->read()));
	set_tra_rate(convert_baud(m_rs232_txbaud->read()));
	set_rcv_rate(convert_baud(m_rs232_rxbaud->read()));

	output_rxd(1);
	output_dcd(0);
	output_dsr(0);
	output_cts(0);
	receive_register_reset();
	transmit_register_reset();
}

void nrm_tvi950_device::device_start()
{
	generic_terminal_device::device_start();

	save_item(NAME(m_state));
	save_item(NAME(m_cmd));
	save_item(NAME(m_need));
	save_item(NAME(m_have));
	save_item(NAME(m_param));
}

void nrm_tvi950_device::device_reset()
{
	generic_terminal_device::device_reset();
	m_state = ST_NORMAL;
	update_serial(0);
}

void nrm_tvi950_device::send_key(uint8_t code)
{
	transmit_byte(code);
}

void nrm_tvi950_device::tra_callback()
{
	output_rxd(transmit_register_get_data_bit());
}

void nrm_tvi950_device::received_byte(uint8_t byte)
{
	term_write(byte);
}


void nrm_tvi950_device::clear_span(unsigned from, unsigned to)
{
	std::fill(&m_buffer[from], &m_buffer[to], 0x20);
}

void nrm_tvi950_device::cursor_down()
{
	if (m_y_pos + 1 < m_height)
	{
		m_y_pos++;
		return;
	}
	std::memmove(row(0), row(1), (m_height - 1) * m_width);
	clear_span((m_height - 1) * m_width, m_height * m_width);
}

void nrm_tvi950_device::term_write(uint8_t data)
{
	switch (m_state)
	{
	case ST_ESC:
		escape(data);
		return;

	case ST_PARAMS:
		m_param[m_have++] = data;
		if (m_have == m_need)
			escape_done();
		return;

	case ST_STATUS:   // ESC f <text> CR loads the status line; not shown
		if (data == 0x0d)
			m_state = ST_NORMAL;
		return;
	}

	if (data >= 0x20)
	{
		generic_terminal_device::term_write(data);   // writes, wraps and scrolls; ignores DEL
		return;
	}

	switch (data)
	{
	case 0x07:   // bell
	case 0x09:   // tab
		generic_terminal_device::term_write(data);
		break;

	case 0x08:   // ^H cursor left
		if (m_x_pos)
			m_x_pos--;
		break;

	case 0x0a:   // ^J cursor down (no carriage return)
		cursor_down();
		break;

	case 0x0b:   // ^K cursor up
		if (m_y_pos)
			m_y_pos--;
		break;

	case 0x0c:   // ^L cursor right
		if (m_x_pos + 1 < m_width)
			m_x_pos++;
		else
		{
			m_x_pos = 0;
			cursor_down();
		}
		break;

	case 0x0d:   // carriage return
		m_x_pos = 0;
		break;

	case 0x1a:   // ^Z clear screen
		clear_span(0, m_width * m_height);
		m_x_pos = m_y_pos = 0;
		break;

	case 0x1b:
		m_state = ST_ESC;
		break;

	case 0x1e:   // ^^ home
		m_x_pos = m_y_pos = 0;
		break;

	default:
		break;
	}
}

void nrm_tvi950_device::escape(uint8_t cmd)
{
	m_state = ST_NORMAL;
	unsigned const here = m_y_pos * m_width + m_x_pos;

	switch (cmd)
	{
	case '-':   // cursor address: page, row, column
		m_need = 3;
		break;
	case '=':   // cursor address: row, column
		m_need = 2;
		break;
	case 'G':   // video attribute
	case '.':   // cursor style
		m_need = 1;
		break;

	case 'T': case 't':   // clear to end of line
		clear_span(here, (m_y_pos + 1) * m_width);
		return;

	case 'Y': case 'y':   // clear to end of screen
		clear_span(here, m_width * m_height);
		return;

	case '*': case '+': case ':': case ';':   // clear screen
		clear_span(0, m_width * m_height);
		m_x_pos = m_y_pos = 0;
		return;

	case 'E':   // insert line: this line and those below move down
		std::memmove(row(m_y_pos + 1), row(m_y_pos), (m_height - 1 - m_y_pos) * m_width);
		clear_span(m_y_pos * m_width, (m_y_pos + 1) * m_width);
		m_x_pos = 0;
		return;

	case 'R':   // delete line: those below move up
		std::memmove(row(m_y_pos), row(m_y_pos + 1), (m_height - 1 - m_y_pos) * m_width);
		clear_span((m_height - 1) * m_width, m_height * m_width);
		m_x_pos = 0;
		return;

	case 'Q':   // insert character
		std::memmove(&m_buffer[here + 1], &m_buffer[here], m_width - 1 - m_x_pos);
		m_buffer[here] = 0x20;
		return;

	case 'W':   // delete character
		std::memmove(&m_buffer[here], &m_buffer[here + 1], m_width - 1 - m_x_pos);
		row(m_y_pos)[m_width - 1] = 0x20;
		return;

	case 'f':   // load status line, up to CR
		m_state = ST_STATUS;
		return;

	default:
		logerror("unhandled escape: ESC %02X '%c'\n", cmd, (cmd >= 0x20 && cmd < 0x7f) ? cmd : '.');
		return;
	}

	m_cmd = cmd;
	m_have = 0;
	m_state = ST_PARAMS;
}

void nrm_tvi950_device::escape_done()
{
	m_state = ST_NORMAL;
	uint8_t const *const p = m_param;

	switch (m_cmd)
	{
	case '-':
	case '=':
	{
		uint8_t const r = p[m_need - 2] - 0x20, c = p[m_need - 1] - 0x20;
		if (r < m_height && c < m_width)
		{
			m_y_pos = r;
			m_x_pos = c;
		}
		else
			logerror("cursor address out of range: ESC %c row %d column %d\n", m_cmd, r, c);
		break;
	}

	case 'G':   // embedded attribute: takes a position, shown as a space
		generic_terminal_device::term_write(0x20);
		break;

	default:
		break;
	}
}

} // anonymous namespace


DEFINE_DEVICE_TYPE_PRIVATE(NRM_TVI950, device_rs232_port_interface, nrm_tvi950_device, "nrm_tvi950", "NRM console terminal (TeleVideo 950 commands)")
