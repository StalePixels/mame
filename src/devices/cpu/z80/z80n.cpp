// license:BSD-3-Clause
// copyright-holders:Andrei I. Holub
/*****************************************************************************

    Z80N

*****************************************************************************/

#include "emu.h"
#include "z80n.h"
#include "z80ndasm.h"
#include "z80.ipp"

#include <algorithm>
#include <iterator>

DEFINE_DEVICE_TYPE(Z80N, z80n_device, "z80n", "Z80N")

std::unique_ptr<util::disasm_interface> z80n_device::create_disassembler()
{
	return std::make_unique<z80n_disassembler>(this);
}

z80n_device::z80n_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: z80_device(mconfig, Z80N, tag, owner, clock)
	, m_out_retn_seen_cb(*this)
	, m_in_nextreg_cb(*this, 0)
	, m_out_nextreg_cb(*this)
	, m_stackless(false)
	, m_stackless_retn_en(false)
	, m_core_30303(false)
	, m_turbo(false)
	, m_turbo_op(false)
{
}

// Opcodes that turbo mode shortens: prefix bytes, then the opcode.
// DD CB d op is 0xddcbNN. Sorted, for binary search. Every other opcode
// keeps standard timing in turbo mode.
static constexpr u32 TURBO_OPCODES[] =
{
	0x0010, // DJNZ e
	0x0018, // JR e
	0x0019, // ADD HL,DE
	0x0023, // INC HL
	0x002b, // DEC HL
	0x0034, // INC (HL)
	0x00cd, // CALL nn
	0x00e3, // EX (SP),HL
	0x00f9, // LD SP,HL
	0xcb06, // RLC (HL)
	0xcb3e, // SRL (HL)
	0xcb46, // BIT 0,(HL)
	0xcbc6, // SET 0,(HL)
	0xdd19, // ADD IX,DE
	0xdd23, // INC IX
	0xdd34, // INC (IX+d)
	0xdd36, // LD (IX+d),n
	0xdd77, // LD (IX+d),A
	0xdd7e, // LD A,(IX+d)
	0xdd86, // ADD A,(IX+d)
	0xdde3, // EX (SP),IX
	0xddf9, // LD SP,IX
	0xed47, // LD I,A
	0xed52, // SBC HL,DE
	0xed57, // LD A,I
	0xed5a, // ADC HL,DE
	0xed5f, // LD A,R
	0xed67, // RRD
	0xed6f, // RLD
	0xed90, // OUTINB
	0xeda0, // LDI
	0xeda1, // CPI
	0xeda2, // INI
	0xeda3, // OUTI
	0xeda4, // LDIX
	0xeda8, // LDD
	0xedac, // LDDX
	0xedb0, // LDIR
	0xedb1, // CPIR
	0xedb2, // INIR
	0xedb3, // OTIR
	0xedb4, // LDIRX
	0xedb8, // LDDR
	0xedbc, // LDDRX
	0xddcb06, // RLC (IX+d)
	0xddcb46, // BIT 0,(IX+d)
	0xddcbc6, // SET 0,(IX+d)
};

bool z80n_device::turbo_opcode(u32 opcode)
{
	return std::binary_search(std::begin(TURBO_OPCODES), std::end(TURBO_OPCODES), opcode);
}

void z80n_device::nmi_stackless_w(bool data)
{
	if (!data)
		m_stackless_retn_en = false;
	m_stackless = data;
}

// Ids from cpu/t80n-debug/t80n_debug.vhd: 0x00-0x19 are A F B C D E H L,
// the same for the alternate set, IXH IXL IYH IYL SPH SPL PCH PCL I R.  The
// others read IM, Halt_FF, IFF2 and IFF1; only a write to 0x1b changes
// them, and only Halt_FF, IFF2 and IFF1.
u8 z80n_device::debug_reg_r(u8 reg)
{
	switch (reg & 0x1f)
	{
	case 0x00: return m_af.b.h;
	case 0x01: return get_f();
	case 0x02: return m_bc.b.h;
	case 0x03: return m_bc.b.l;
	case 0x04: return m_de.b.h;
	case 0x05: return m_de.b.l;
	case 0x06: return m_hl.b.h;
	case 0x07: return m_hl.b.l;
	case 0x08: return m_af2.b.h;
	case 0x09: return m_af2.b.l;
	case 0x0a: return m_bc2.b.h;
	case 0x0b: return m_bc2.b.l;
	case 0x0c: return m_de2.b.h;
	case 0x0d: return m_de2.b.l;
	case 0x0e: return m_hl2.b.h;
	case 0x0f: return m_hl2.b.l;
	case 0x10: return m_ix.b.h;
	case 0x11: return m_ix.b.l;
	case 0x12: return m_iy.b.h;
	case 0x13: return m_iy.b.l;
	case 0x14: return m_sp.b.h;
	case 0x15: return m_sp.b.l;
	case 0x16: return m_pc.b.h;
	case 0x17: return m_pc.b.l;
	case 0x18: return m_i;
	case 0x19: return (m_r & 0x7f) | (m_r2 & 0x80);
	default: return (BIT(m_im, 0, 2) << 4) | ((m_halt ? 1 : 0) << 2) | ((m_iff2 ? 1 : 0) << 1) | (m_iff1 ? 1 : 0);
	}
}

void z80n_device::debug_reg_w(u8 reg, u8 data)
{
	switch (reg & 0x1f)
	{
	case 0x00: m_af.b.h = data; break;
	case 0x01: set_f(data); break;
	case 0x02: m_bc.b.h = data; break;
	case 0x03: m_bc.b.l = data; break;
	case 0x04: m_de.b.h = data; break;
	case 0x05: m_de.b.l = data; break;
	case 0x06: m_hl.b.h = data; break;
	case 0x07: m_hl.b.l = data; break;
	case 0x08: m_af2.b.h = data; break;
	case 0x09: m_af2.b.l = data; break;
	case 0x0a: m_bc2.b.h = data; break;
	case 0x0b: m_bc2.b.l = data; break;
	case 0x0c: m_de2.b.h = data; break;
	case 0x0d: m_de2.b.l = data; break;
	case 0x0e: m_hl2.b.h = data; break;
	case 0x0f: m_hl2.b.l = data; break;
	case 0x10: m_ix.b.h = data; break;
	case 0x11: m_ix.b.l = data; break;
	case 0x12: m_iy.b.h = data; break;
	case 0x13: m_iy.b.l = data; break;
	case 0x14: m_sp.b.h = data; break;
	case 0x15: m_sp.b.l = data; break;
	case 0x16: m_pc.b.h = data; break;
	case 0x17: m_pc.b.l = data; break;
	case 0x18: m_i = data; break;
	case 0x19: m_r = data & 0x7f; m_r2 = data & 0x80; break;
	case 0x1b:
		if (BIT(data, 2))
			halt();
		else
			leave_halt();
		m_iff2 = BIT(data, 1);
		m_iff1 = BIT(data, 0);
		break;
	default: break;
	}
}

void z80n_device::device_reset()
{
	z80_device::device_reset();
	m_stackless = false;
	m_stackless_retn_en = false;
}

template <bool REENTER>
Z80_INLINE bool z80n_device::take_nmi_ext(u8 step_in)
{
	using Derived = z80n_device;
	constexpr u8 MODE = MODE_NMI;
	constexpr u8 op = 0;
	const u8 step = REENTER ? step_in : 1;
	switch (step)
	{
	case 1:
		leave_halt(); m_iff1 = 0; R++;
		[[fallthrough]];
	case TICK(2, 5)
		[[fallthrough]];
	case 3:
		m_out_nextreg_cb(0xc2, u8(PC));
		m_out_nextreg_cb(0xc3, PC >> 8);
		if (m_stackless)
		{
			m_stackless_retn_en = true;
			SP -= 2;
			[[fallthrough]];
		}
		else
		{
			[[fallthrough]];
		case WM16_SP(4, PC)
			[[fallthrough]];
		}
	case 8:
		PC = 0x0066;
		WZ = PC;
		set_service_attention<SA_NMI_PENDING, 0>();
		if (HAS_LDAIR_QUIRK)
			reset_pv_after_ldair();
	}
	return false;
}

template <bool REENTER>
Z80_INLINE bool z80n_device::retn_ext(u8 op, u8 step_in)
{
	using Derived = z80n_device;
	constexpr u8 MODE = MODE_ED;
	const u8 step = REENTER ? step_in : 1;
	u8 rd_lo = 0, rd_hi = 0;
	u16 val = 0;
	switch (step)
	{
	case 1:
		m_out_retn_seen_cb(1);
		if (m_stackless_retn_en)
		{
			m_stackless_retn_en = false;
			SP += 2;
			WZ_L = m_in_nextreg_cb(0xc2);
			WZ_H = m_in_nextreg_cb(0xc3);
			PC = WZ;
		}
		else
		{
			m_stackless_retn_en = false;
			[[fallthrough]];
		case POP(2, val)
			PC = val;
		}
		WZ = PC;
		m_iff1 = m_iff2;
	}
	return false;
}

template <bool REENTER, bool NOMREQ_EN>
Z80_INLINE bool z80n_device::decode_ed_ext(u8 op, u8 step_in)
{
	using Derived = z80n_device;
	constexpr u8 MODE = MODE_ED;
	const u8 step = REENTER ? step_in : 1;
	u8 rd_lo = 0, rd_hi = 0;
	u16 val = 0;

	switch (op)
	{
	case 0x23: // swapnib
		A = (A << 4) | (A >> 4);
		return false;

	case 0x24: // mirror a
		A = bitswap<8>(A, 0, 1, 2, 3, 4, 5, 6, 7);
		return false;

	case 0x27: // test *
		switch (step)
		{
		case 1:
			TDAT_H = A;
			[[fallthrough]];
		case ACC(2, m_mreq_cycles, TDAT8 = Derived::arg_read())
			[[fallthrough]];
		case 3:
			PC++; alu(4, TDAT8); A = TDAT_H;
		}
		return false;

	case 0x28: // bsla de,b
		DE <<= std::min(B & 31, 16);
		return false;

	case 0x29: // bsra de,b
	{
		const u16 fill = (DE & 0x8000) ? ~u16(0) : u16(0);
		DE = (DE >> std::min(B & 31, 16)) | (fill << (16 - std::min(B & 31, 16)));
		return false;
	}

	case 0x2a: // bsrl de,b
		DE >>= std::min(B & 31, 16);
		return false;

	case 0x2b: // bsrf de,b
		DE = (DE >> std::min(B & 31, 16)) | (~u16(0) << (16 - std::min(B & 31, 16)));
		return false;

	case 0x2c: // brlc de,b
		DE = (DE << (B & 15)) | (DE >> (16 - (B & 15)));
		return false;

	case 0x30: // mul d,e
		DE = D * E;
		return false;

	case 0x31: // add hl,a
		HL += A;
		return false;

	case 0x32: // add de,a
		DE += A;
		return false;

	case 0x33: // add bc,a
		BC += A;
		return false;

	case 0x34: // add hl,**
		switch (step)
		{
		case ARG16(1, val)
			HL += val;
			[[fallthrough]];
		case TICK(5, 2)
		}
		return false;

	case 0x35: // add de,**
		switch (step)
		{
		case ARG16(1, val)
			DE += val;
			[[fallthrough]];
		case TICK(5, 2)
		}
		return false;

	case 0x36: // add bc,**
		switch (step)
		{
		case ARG16(1, val)
			BC += val;
			[[fallthrough]];
		case TICK(5, 2)
		}
		return false;

	case 0x8a: // push ** (big-endian immediate)
		switch (step)
		{
		case ARG8(1)
			[[fallthrough]];
		case 3:
			SP--;
			[[fallthrough]];
		case ACC(4, m_mreq_cycles, write_stack<Derived>(SP, TDAT8))
			[[fallthrough]];
		case ARG8(5)
			[[fallthrough]];
		case 7:
			SP--;
			[[fallthrough]];
		case ACC(8, m_mreq_cycles, write_stack<Derived>(SP, TDAT8))
			[[fallthrough]];
		// the low byte is read again
		case ACC(9, m_mreq_cycles, Derived::data_read(u16(PC - 1)))
		}
		return false;

	case 0x90: // outinb
		switch (step)
		{
		case ACC(1, m_mreq_cycles, TDAT8 = Derived::data_read(HL))
			[[fallthrough]];
		case ACC(2, m_iorq_cycles, m_io.write_interruptible(BC, TDAT8))
			[[fallthrough]];
		case 3:
			HL++;
			if (!m_turbo_op)
			{
				TICK_STEP(1, 4)
			}
		}
		return false;

	case 0x91: // nextreg *,*
		switch (step)
		{
		case ARG16(1, TDAT)
			m_out_nextreg_cb(TDAT_L, TDAT_H);
			[[fallthrough]];
		// the value byte is read twice more
		case ACC(5, m_mreq_cycles, Derived::data_read(u16(PC - 1)))
			[[fallthrough]];
		case ACC(6, m_mreq_cycles, Derived::data_read(u16(PC - 1)))
		}
		return false;

	case 0x92: // nextreg *,a
		switch (step)
		{
		case ARG8(1)
			m_out_nextreg_cb(TDAT8, A);
			[[fallthrough]];
		// the register byte is read twice more
		case ACC(3, m_mreq_cycles, Derived::data_read(u16(PC - 1)))
			[[fallthrough]];
		case ACC(4, m_mreq_cycles, Derived::data_read(u16(PC - 1)))
		}
		return false;

	case 0xc7: // nextreg a,*
		if (m_core_30303)
		{
			switch (step)
			{
			case ARG8(1)
				A = m_in_nextreg_cb(TDAT8);
				[[fallthrough]];
			case TICK(3, 2)
			}
		}
		else
		{
			illegal_2(0xed, op);
		}
		return false;

	case 0x93: // pixeldn
		if (0x07 != (H & 0x07))
			HL = HL + 0x100;
		else if (0xe0 != (L & 0xe0))
			HL = (HL & 0xf8ff) + 0x20;
		else
			HL = (HL & 0xf81f) + 0x800;
		return false;

	case 0x94: // pixelad
		HL = 0x4000 + ((D & 0xc0) << 5) + ((D & 0x07) << 8) + ((D & 0x38) << 2) + (E >> 3);
		return false;

	case 0x95: // setae
		A = 0x80 >> (E & 7);
		return false;

	case 0x98: // jp (c)
		switch (step)
		{
		case ACC(1, m_iorq_cycles, TDAT8 = m_io.read_interruptible(BC))
			[[fallthrough]];
		case 2:
			PC = (PC & 0xc000) + (TDAT8 << 6);
			[[fallthrough]];
		case TICK(3, 1)
		}
		return false;

	case 0xa4: // ldix
	case 0xac: // lddx
	case 0xb4: // ldirx
	case 0xbc: // lddrx
		switch (step)
		{
		case ACC(1, m_mreq_cycles, TDAT8 = Derived::data_read(HL))
			[[fallthrough]];
		case 2:
			if (TDAT8 != A)
			{
				ACC_STEP(2, m_mreq_cycles, Derived::data_write(DE, TDAT8))
			}
			else
			{
				// the skipped write reads (DE)
				ACC_STEP(2, m_mreq_cycles, Derived::data_read(DE))
			}
			[[fallthrough]];
		case 3:
			if (!m_turbo_op)
			{
				TICK_STEP(2, 4)
			}
			[[fallthrough]];
		case 4:
			HL += (op & 0x08) ? -1 : 1;
			DE++;
			BC--;
			if ((op & 0x10) && BC != 0)
			{
				TICK_STEP(3, 5)
				[[fallthrough]];
			case 5:
				if (!m_turbo_op)
				{
					TICK_STEP(2, 6)
				}
				[[fallthrough]];
			case 6:
				PC -= 2;
			}
		}
		return false;

	case 0xa5: // ldws
		switch (step)
		{
		case ACC(1, m_mreq_cycles, TDAT8 = Derived::data_read(HL))
			[[fallthrough]];
		case ACC(2, m_mreq_cycles, Derived::data_write(DE, TDAT8))
			[[fallthrough]];
		case 3:
			L++; inc(D);
		}
		return false;

	case 0xb7: // ldpirx
		switch (step)
		{
		case ACC(1, m_mreq_cycles, TDAT8 = Derived::data_read((HL & 0xfff8) + (E & 7)))
			[[fallthrough]];
		case 2:
			if (TDAT8 != A)
			{
				ACC_STEP(2, m_mreq_cycles, Derived::data_write(DE, TDAT8))
			}
			else
			{
				// the skipped write reads (DE)
				ACC_STEP(2, m_mreq_cycles, Derived::data_read(DE))
			}
			[[fallthrough]];
		case TICK(3, 2)
			[[fallthrough]];
		case 4:
			DE++;
			BC--;
			if (BC != 0)
			{
				case TICK(5, 5)
					[[fallthrough]];
			case 6:
				PC -= 2;
			}
		}
		return false;

	default:
		illegal_2(0xed, op);
		return false;
	}
}

void z80n_device::device_start()
{
	z80_device::device_start();
	save_item(NAME(m_stackless));
	save_item(NAME(m_stackless_retn_en));
	save_item(NAME(m_core_30303));
	save_item(NAME(m_turbo));
	save_item(NAME(m_turbo_op));
	init_exec_fn<z80n_device>();
}
