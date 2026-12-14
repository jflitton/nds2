// license:BSD-3-Clause
// copyright-holders:Jeff Flitton
#ifndef MAME_NRM_NRM_TERM_H
#define MAME_NRM_NRM_TERM_H

#pragma once

#include "bus/rs232/rs232.h"


// Serial terminal for the NRM console that understands the TeleVideo 950
// commands OS88's console driver sends (its terminal table at DS:0604).
DECLARE_DEVICE_TYPE(NRM_TVI950, device_rs232_port_interface)

#endif // MAME_NRM_NRM_TERM_H
