#!/usr/bin/env python3
"""Generate MRAs for the Atari68K core straight from MAME source. Engine: RodimusCoresMaster_MiSTer/tools/mra_lib.py
(its docstring has the release layout, the ioctl index map and the game-ID block).

Usage:
    gen_mra.py <releases_dir> [set ...]      (no sets: every supported set)
    gen_mra.py --check                       every GAME() in DRIVERS accounted for, every ROM_START parsed
"""
import re
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "RodimusCoresMaster_MiSTer" / "tools"))
import mra_lib


class Core(mra_lib.Core):
    RBF = "Atari68K"
    DRIVERS = ["gauntlet.cpp", "eprom.cpp", "foodf.cpp", "klax.cpp", "atarisy1.cpp", "vindictr.cpp", "blstroid.cpp", "skullxbo.cpp", "xybots.cpp", "badlands.cpp",
               "badlands_m.cpp"]      # badlands_m.cpp: Bad Lands INPUT_PORTS (no GAME())
    # klax.cpp bootlegs: a Z80 + 2 x MSM5205 sound board in place of the OKI M6295, their own 68000 map (EEPROM unlock /
    # IRQ ack at 260004 / 260006, audio RAM at 3F0F00), playfield tiles in another layout, MO origin (8, 7): other hardware
    SKIP = {"klax5bl": "bootleg: Z80 + 2 x MSM5205 sound, own map / tile layout (other hardware)",
            "klax5bl2": "bootleg: Z80 + 2 x MSM5205 sound, own map / tile layout (other hardware)",
            "klax5bl3": "bootleg: Z80 + 2 x MSM5205 sound (encrypted Z80), MAME NOT_WORKING (other hardware)",
            "atarisy1": "System 1 BIOS root (MACHINE_IS_BIOS_ROOT): no game"}
    # System 1 sets not shipped (not verified against MAME in the sim)
    SYS1_PENDING = {"reliefs1": "Relief Pitcher prototype: no ROM set available to verify against MAME"}
    SKIP.update(SYS1_PENDING)
    MACRO_HEADERS = ["atarijsa.h"]
    CLK_HZ, FRAME_HZ = 42_954_545, 14_318_181 / 2 / (456 * 262)   # rtl/pll outclk_0 set 0; Gauntlet / Escape frame rate
    ART_NATIVE = (336, 240)                                          # Gauntlet / Escape visible raster
    ART_NATIVE_BY = {"foodf": (256, 224), "blstroid": (640, 240),   # Food Fight / Blasteroids / Skull & Crossbones
                     "skullxbo": (672, 240)}                         # visible raster
    REGIONS = {}                    # every region is placed per machine (REGION_OVERRIDE), packed from index-0 byte 0
    IGNORED_REGIONS = {"plds", "pals",  # GAL16V8 equations: board logic, not loaded
                       "motherbrd_proms"}   # System 1 TTL motherboard timing PROMs: not read by the emulation

    # Board variants (game-ID byte 0): 0 test card, 1 Gauntlet, 2 Escape, 3 Food Fight, 4 Klax. Second item = submodel
    # (game-ID byte 64): Gauntlet = slapstic slot (0: 137412-104, 1: -106, 2: -107, 3: -118);
    # Escape = 0 eprom (2x 68000, JSA I), 1 klaxp (1x 68000, JSA II), 2 guts (JSA II, own playfield tile ROMs).
    # System 1 = slapstic (0: 137412-103, 1: -107, 2: -105, 3: -108, 4: -109, 5: -110, 6: none).
    SUPPORTED = {
        ("gauntlet", "init_gauntlet"): (1, 0),
        ("gauntlet2", "init_gauntlet"): (1, 1),
        ("gaunt2p", "init_gauntlet"): (1, 2),
        ("vindctr2", "init_vindctr2"): (1, 3),
        ("eprom", "empty_init"): (2, 0),
        ("klaxp", "empty_init"): (2, 1),
        ("guts", "empty_init"): (2, 2),
        ("foodf", "empty_init"): (3, 0),
        ("klax", "empty_init"): (4, 0),
        ("marble", "init_marble"): (5, 0),
        ("peterpak", "init_peterpak"): (5, 1),
        ("indytemp", "init_indytemp"): (5, 2),
        ("roadrunn", "init_roadrunn"): (5, 3),
        ("roadb109", "init_roadblst"): (5, 4),
        ("roadb110", "init_roadblst"): (5, 5),
        ("reliefs1", "init_reliefs1"): (5, 6),
        ("vindictr", "empty_init"): (7, 0),
        ("xybots", "empty_init"): (6, 0),          # Xybots (no submodel)
        ("blstroid", "empty_init"): (9, 0),
        ("skullxbo", "empty_init"): (10, 0),
        ("badlands", "init_badlands"): (8, 0),
    }
    # System 1 game_cfg bytes 23-25 (after the role bases): input mode (0 none, 1 trackball, 2 digital stick through
    # the ADC, 3 analog stick P1, 4 steering + pedal, 5 analog sticks P1 / P2) and flags (bit 0 speech board, bit 1
    # MO timer interrupts, bit 2 ADC); byte 23 (tile banks) and flag bit 3 (16 KB alpha ROM) come from the set's regions
    SYS1 = {"marble": (1, 0), "peterpak": (2, 4), "indytemp": (2, 5), "roadrunn": (3, 7), "roadb109": (4, 7),
            "roadb110": (4, 7), "reliefs1": (5, 7)}
    # Road Blasters: MAME's gas is the analog pedal (IPT_PEDAL), not a button, so button 1 is free and named "Gas"
    # here; the top level feeds it into the pedal together with D-pad up / left stick up
    BUTTONS_BY_MACHINE = {m: {1: "Gas", 2: "Lasers", 3: "Special Weapon"} for m in ("roadb109", "roadb110")}
    # Vindicators: tank controls = two 2-way sticks (left stick up / down = D-pad / left analog stick, right stick up /
    # down = right analog stick or buttons 5 / 6) + 4 buttons per player
    BUTTONS_BY_MACHINE["vindictr"] = {1: "Left Fire", 2: "Left Thumb", 3: "Right Fire", 4: "Right Thumb",
                                      5: "R Down", 6: "R Up"}
    # Bad Lands: button 1 = gas pedal (MAME's fake PEDALS port), button 2 = start / fire; steering wheels come on the
    # analog bus (top level: ctl_dial_mame)
    BUTTONS_BY_MACHINE["badlands"] = {1: "Gas", 2: "Start / Fire"}
    SERIES_BY_PARENT = {"badlands": ("Bad Lands", "Driving")}
    BUTTONS_BY_MACHINE["xybots"] = {1: "Fire", 2: "Twist Left", 3: "Twist Right"}    # MAME names carry a "P1 " prefix
    # Food Fight keeps its scores in work RAM, not in the X2212 (owner HW test 2026-12-09: scores lost on reload), so its
    # save file = the X2212 image (256 bytes) + the hiscore.dat ranges (owner rule: "save both"; top level splits index 4,
    # NamcoSystem1 pattern). Init frames measured in the core (board_tb +hwlo / +hwhi write tap, 2026-12-09).
    HISCORE_INIT_FRAME = {"foodf": 59, "foodf2": 59, "foodf1": 59, "foodfc": 59}
    HS_BOTH = {"foodf"}                                   # machines whose .nvm = NVRAM + hiscore ranges
    FOODF_CLK_PER_FRAME = 6 * 384 * 259                   # clock set 1 (36.288 MHz CLK_SYS): pixel = clk / 6, 384 x 259
    # Players 3 / 4 (top level: joystick_2 / joystick_3, ctl_ids34): Gauntlet / Gauntlet II are 4-player cabinets; the
    # driver's "2 Players" versions (gauntlet2p*, gaunt22p*) and Vindicators Part II keep their players 3 / 4 and COIN4
    # inputs idle (port_fixup)
    FOUR_PLAYERS = True
    # mra_lib NVRAM: every board keeps its settings / scores in its own NVRAM (RAM block 0), so the MRAs carry the
    # index-4 NVRAM block and no hiscore. Bytes per machine: EEPROM 2804 = 512 (Gauntlet / Escape boards),
    # X2212 = 256 x 4 bits, one byte each (Food Fight), EEPROM 2816 = 2048 (Klax).
    NVRAM = {"xybots": 512, "gauntlet": 512, "gaunt2p": 512, "gauntlet2": 512, "vindctr2": 512,
                  "eprom": 512, "klaxp": 512, "guts": 512, "foodf": 256, "klax": 2048, "badlands": 2048,
             **{m: 512 for m in SYS1}, "vindictr": 512, "blstroid": 512, "skullxbo": 2048}

    # Index-0 layout per machine: regions packed from byte 0 in ROLE order, each sized to its extent over the
    # machine's sets (4 KB pages). The base of every role goes to game-ID bytes 65+ (index0 hook), so the board never
    # hard-codes a base. A role a machine lacks gets base 0xFFFF (pages).
    ROLES = ["maincpu_hi", "maincpu_lo", "extra_hi", "extra_lo", "snd", "chars", "proms", "nvram", "oki", "obj",
             "tiles"]       # game-ID role order (bytes 65-86)
    # Packing order in index 0: chars / nvram / obj first, so index-0 bytes 0x0000-0x7FFF (the dispatcher's gfx window,
    # caught in BRAM during the download) hold every board's alpha / char tiles and all of Food Fight's graphics + NVRAM.
    PACK_ORDER = ["chars", "nvram", "obj", "maincpu_hi", "maincpu_lo", "extra_hi", "extra_lo", "snd", "proms", "oki",
                  "tiles"]
    ROLE_OF = {"audiocpu": "snd", "jsa:cpu": "snd", "jsa:oki1": "oki", "spr_tiles": "obj", "sprites": "obj",
               "alpha": "chars"}
    # System 1: alpha chars + graphics PROMs first (gfx window: chars 0x0000, proms 0x4000); tiles packed per plane
    # (bank b plane p of the 0x80000-per-bank "tiles" region at ((b - 1) * 6 + p) * 0x8200: planes use 32 KB of their
    # 64 KB slot; the 0x200 skew puts a tile's planes 4 / 5 on other tile cache lines than its planes 0-3)
    PACK_ORDER_BY = {m: ["chars", "proms", "maincpu_hi", "maincpu_lo", "snd", "tiles"] for m in SYS1}
    SYS1_SLOT = 0x8200
    SKULL_SKEW = 0x800              # Skull & Crossbones: sprite plane 4 offset in the store (see pre_place)
    EXTENT = {
        # Xybots: program 0x18000 per lane loaded (0x30000-0x3FFFF reads 0: board); tiles / sprites 4 bpp packed in 8-bit
        # regions (a tile = 32 contiguous bytes), sprites 0x70000 of 0x80000 loaded
        "xybots": dict(maincpu_hi=0x18000, maincpu_lo=0x18000, snd=0x10000, chars=0x2000, obj=0x80000, tiles=0x40000),
        "gauntlet": dict(maincpu_hi=0x28000, maincpu_lo=0x28000, snd=0x10000, chars=0x4000, proms=0x1000, obj=0x40000),
        "gaunt2p": dict(maincpu_hi=0x28000, maincpu_lo=0x28000, snd=0x10000, chars=0x4000, proms=0x1000, obj=0x40000),
        "gauntlet2": dict(maincpu_hi=0x30000, maincpu_lo=0x30000, snd=0x10000, chars=0x4000, proms=0x1000, obj=0x60000),
        "vindctr2": dict(maincpu_hi=0x40000, maincpu_lo=0x40000, snd=0x10000, chars=0x4000, proms=0x1000, obj=0xc0000),
        "eprom": dict(maincpu_hi=0x50000, maincpu_lo=0x50000, extra_hi=0x10000, extra_lo=0x10000, snd=0x10000,
                      chars=0x4000, obj=0x100000),
        "klaxp": dict(maincpu_hi=0x10000, maincpu_lo=0x10000, snd=0x10000, chars=0x4000, oki=0x20000, obj=0x40000),
        "guts": dict(maincpu_hi=0x20000, maincpu_lo=0x20000, snd=0x10000, chars=0x4000, oki=0x20000, obj=0x100000,
                     tiles=0xc0000),
        "foodf": dict(maincpu_hi=0x8000, maincpu_lo=0x8000, chars=0x2000, proms=0x1000, nvram=0x1000, obj=0x4000),
        "klax": dict(maincpu_hi=0x20000, maincpu_lo=0x20000, oki=0x20000, obj=0x20000, tiles=0x40000),
        "badlands": dict(maincpu_hi=0x20000, maincpu_lo=0x20000, snd=0x10000, obj=0x30000, tiles=0x60000),
        # System 1: tiles = banks x 6 planes x 0x8200, rounded up to a 4 KB page
        **{m: dict(maincpu_hi=0x44000, maincpu_lo=0x44000, snd=0x10000, chars=0x4000, proms=0x1000,
                   tiles=-(-nb * 6 * 0x8200 // 0x1000) * 0x1000)
           for m, nb in (("marble", 2), ("peterpak", 3), ("indytemp", 4), ("roadrunn", 6), ("roadb109", 7),
                         ("roadb110", 7), ("reliefs1", 6))},
        "vindictr": dict(maincpu_hi=0x30000, maincpu_lo=0x30000, snd=0x10000, chars=0x4000, obj=0x100000),
        "blstroid": dict(maincpu_hi=0x20000, maincpu_lo=0x20000, snd=0x10000, obj=0x100000, tiles=0x40000),
        "skullxbo": dict(maincpu_hi=0x40000, maincpu_lo=0x40000, snd=0x10000, chars=0x8000, oki=0x40000, obj=0x191000,
                         tiles=0xa0000),             # obj: 0x190000 + SKULL_SKEW, rounded up to a 4 KB page
    }
    # 16-bit graphics regions loaded ROM_LOAD16_BYTE (Klax: 4 bpp packed tiles): the engine splits them into _hi (even
    # bytes) / _lo (odd bytes) lanes; the _hi lane sits at the role base, the _lo lane right after it (region -> (role,
    # lane size)). The board reads a tile row from both lanes (the lane size is its plane stride).
    LANES = {"klax": {"sprites": ("obj", 0x10000), "tiles": ("tiles", 0x20000)}}
    ROLE_OF_BY_MACHINE = {"foodf": {"tiles": "chars"}, "vindictr": {"sprites_pf": "obj"}, "skullxbo": {"playfield": "tiles"}}

    _G = [("803000",), ("803002",), ("803004",), ("803006",), ("803008",), ("COIN",)]
    # Every list has 6 entries (absent tag "-" = idle 0xFF, no inputs): mra_lib sizes the idle bytes by this list but the
    # DIP selects by PORTS (6), and the top level reads the game-ID block at fixed offsets (4-9 idle, 10-15 DIP select,
    # 16-63 input map, 64+ game_cfg). A shorter list shifts game_cfg (Food Fight's 2 ports moved it to byte 60).
    _E = [("260000_hi",), ("260010_lo",), ("260010_hi",), ("JSAI", "JSAII"), ("-",), ("-",)]
    PORTS_BY_MACHINE = {# Xybots: FFE100 low / high byte, FFE200 high byte (service; 9-11 = AUDBUSY / 256H / VBLANK from
                        # the board), coins on the JSA I board's port (swapped: bit 0 = coin 2)
                        "xybots": [("FFE100_lo",), ("FFE100_hi",), ("FFE200_hi",), ("JSAI",), ("-",), ("-",)],
                        "gauntlet": _G, "gaunt2p": _G, "gauntlet2": _G, "vindctr2": _G,
                        "eprom": _E, "klaxp": _E, "guts": _E,
                        "klax": [("P1_lo",), ("P1_hi",), ("P2_lo",), ("P2_hi",), ("-",), ("-",)],
                        "foodf": [("SYSTEM",), ("DSW",), ("-",), ("-",), ("-",), ("-",)],
                        # Bad Lands: FE4000 low byte, the sound board's coin bits, the pedals (fake port in MAME)
                        "badlands": [("FE4000",), ("AUDIO",), ("PEDALS",), ("-",), ("-",), ("-",)],
                        # System 1: F60000 low byte, 1820 (coins, read by the 6502), IN0 (digital stick through the
                        # ADC), F60000 high byte (indytempc flip-screen setting); analog ports come on their own bus
                        **{m: [("F60000_lo",), ("1820",), ("IN0",) if m in ("peterpak", "indytemp") else ("-",),
                               ("F60000_hi",), ("-",), ("-",)] for m in SYS1},
                        "vindictr": [("260000_hi",), ("260010_lo",), ("260010_hi",), ("JSAI",), ("260020_hi",), ("-",)],
                        # Blasteroids: IN0 / IN1 low bytes (buttons, HBLANK / VBLANK / JSA bits come from the board),
                        # JSA I coins; the dials (IPT_DIAL) come on the analog bus
                        "blstroid": [("IN0_lo",), ("IN1_lo",), ("JSAI",), ("-",), ("-",), ("-",)],
                        # Skull & Crossbones: FF5800 high byte (P1), FF5802 low byte (HBLANK / VBLANK / JSA from the
                        # board, service) and high byte (P2), JSA II coins
                        "skullxbo": [("FF5800_hi",), ("FF5802_lo",), ("FF5802_hi",), ("JSAII",), ("-",), ("-",)]}
    JSA_PORTS = {"eprom": "jsa_i_ioports", "klaxp": "jsa_ii_ioports", "guts": "jsa_ii_ioports", "vindictr": "jsa_i_ioports"}
    JSA_SPLIT = {"xybots": ("FFE100", "FFE200")}       # 16-bit ports split per byte (other JSA machines: 260000 / 260010)
    JSA_PORTS_X = {"xybots": "jsa_i_ioports_swapped_coins"}

    def hiscore_xml(self, g):
        if g["machine"] not in self.HS_BOTH:
            return super().hiscore_xml(g)
        lines = self.hiscores.get(g["name"]) or self.hiscores.get(g["parent"] or "")
        frame = self.HISCORE_INIT_FRAME.get(g["name"], self.HISCORE_INIT_FRAME.get(g["parent"] or ""))
        if not lines or frame is None:
            print(f'{g["name"]}: no hiscore.dat entry / measured init frame, NVRAM only')
            return super().hiscore_xml(g)
        ents = []
        for line in lines:
            if line.startswith("@delay="):
                continue
            f = line.split(",")
            if f[0] != "@:maincpu" or f[1] != "program":
                raise SystemExit(f'{g["name"]}: unsupported hiscore.dat line {line}')
            ents.append((int(f[2], 16), int(f[3], 16), int(f[4], 16), int(f[5], 16)))
        total = sum(n for _, n, _, _ in ents)
        assert total <= 256, (g["name"], total)                 # top level HS_SCOREWIDTH 8
        rows = "\n".join(f"            {a >> 24 & 0xFF:02X} {a >> 16 & 0xFF:02X} {a >> 8 & 0xFF:02X} {a & 0xFF:02X} "
                         f"{n >> 8:02X} {n & 0xFF:02X} {st:02X} {en:02X}" for a, n, st, en in ents)
        wait = (frame + 2) * self.FOODF_CLK_PER_FRAME
        header = " ".join(f"{b:02X}" for b in wait.to_bytes(4, "big")) + " " + self.HISCORE_HEADER_TAIL
        nv = self.NVRAM[g["machine"]]
        return f"""
    <rom index="3" md5="none">
        <part>
            {header}
{rows}
        </part>
    </rom>
    <rom index="4"></rom>
    <nvram index="4" size="{nv + total}"></nvram>
"""

    def four_player(self, g):
        return g["inputs"] == "gauntlet" and "2 Players" not in g["desc"]

    def port_fixup(self, g, ports):
        m = g["machine"]
        if m in self.PORTS_BY_MACHINE and self.PORTS_BY_MACHINE[m] is self._G and not self.four_player(g):
            # 2-player versions: players 3 / 4 and COIN4 idle
            for tag in ("803004", "803006") if g["inputs"] == "gauntlet" else ():
                ports[tag] = [dict(f, kind="unused") if f["kind"] == "input" else f for f in ports[tag]]
            ports["COIN"] = [dict(f, kind="unused") if f.get("type") == "COIN4" else f for f in ports["COIN"]]
        if m in self.JSA_PORTS:
            # 16-bit ports: one 8-bit MRA port per used byte. Coins sit on the JSA board's own port.
            for tag in ("260000", "260010"):
                ports[tag + "_lo"] = [f for f in ports[tag] if f["mask"] & 0xFF]
                ports[tag + "_hi"] = [dict(f, mask=f["mask"] >> 8, default=f["default"] >> 8) for f in ports[tag] if f["mask"] & 0xFF00]
            if m == "vindictr":
                ports["260020_hi"] = [dict(f, mask=f["mask"] >> 8, default=f["default"] >> 8) for f in ports["260020"] if f["mask"] & 0xFF00]
            jsa = self.parse_inputs((self.core / "Useful Information" / "mame" / "atarijsa.cpp").read_text())
            ports.update(jsa(self.JSA_PORTS[m]))
        if m in self.JSA_PORTS_X:
            for tag in self.JSA_SPLIT[m]:
                ports[tag + "_lo"] = [f for f in ports[tag] if f["mask"] & 0xFF]
                ports[tag + "_hi"] = [dict(f, mask=f["mask"] >> 8, default=f["default"] >> 8) for f in ports[tag] if f["mask"] & 0xFF00]
            jsa = self.parse_inputs((self.core / "Useful Information" / "mame" / "atarijsa.cpp").read_text())
            ports.update(jsa(self.JSA_PORTS_X[m]))
        if m in self.SYS1:
            ports["F60000_lo"] = [f for f in ports["F60000"] if f["mask"] & 0xFF]
            ports["F60000_hi"] = [dict(f, mask=f["mask"] >> 8, default=f["default"] >> 8,
                                       **({"settings": [(v >> 8, n) for v, n in f["settings"]]} if f["kind"] == "dip" else {}))
                                  for f in ports["F60000"] if f["mask"] & 0xFF00]
        if m == "skullxbo":
            for tag in ("FF5800", "FF5802"):
                ports[tag + "_lo"] = [f for f in ports[tag] if f["mask"] & 0xFF]
                ports[tag + "_hi"] = [dict(f, mask=f["mask"] >> 8, default=f["default"] >> 8) for f in ports[tag] if f["mask"] & 0xFF00]
            jsa = self.parse_inputs((self.core / "Useful Information" / "mame" / "atarijsa.cpp").read_text())
            ports.update(jsa("jsa_ii_ioports"))
        if m == "blstroid":
            for tag in ("IN0", "IN1"):
                ports[tag + "_lo"] = [f for f in ports[tag] if f["mask"] & 0xFF]
            jsa = self.parse_inputs((self.core / "Useful Information" / "mame" / "atarijsa.cpp").read_text())
            ports.update(jsa("jsa_i_ioports"))
        if m == "klax":
            # 16-bit ports P1 / P2 (260000 / 260002): one 8-bit MRA port per byte; a DIP's settings move with its mask
            for tag in ("P1", "P2"):
                ports[tag + "_lo"] = [f for f in ports[tag] if f["mask"] & 0xFF]
                ports[tag + "_hi"] = [dict(f, mask=f["mask"] >> 8, default=f["default"] >> 8,
                                           **({"settings": [(v >> 8, n) for v, n in f["settings"]]} if f["kind"] == "dip" else {}))
                                      for f in ports[tag] if f["mask"] & 0xFF00]
        return ports

    def role(self, machine, region):
        return self.ROLE_OF_BY_MACHINE.get(machine, {}).get(region, self.ROLE_OF.get(region, region))

    def bases(self, machine):
        out, a = {}, 0
        for r in self.PACK_ORDER_BY.get(machine, self.PACK_ORDER):
            if r in self.EXTENT[machine]:
                out[r] = a
                a += self.EXTENT[machine][r]
        return out

    @property
    def REGION_OVERRIDE(self):
        ov = {}
        for m, ext in self.EXTENT.items():
            b = self.bases(m)
            regs = {"maincpu_hi", "maincpu_lo", "extra_hi", "extra_lo", "audiocpu", "jsa:cpu", "chars", "proms",
                    "nvram", "jsa:oki1", "spr_tiles", "sprites", "tiles", "alpha", "playfield", "sprites_pf"}
            ov[m] = {g: (0, b[self.role(m, g)], ext[self.role(m, g)]) for g in regs if self.role(m, g) in b}
        for m, lanes in self.LANES.items():
            b = self.bases(m)
            ov[m]["oki"] = (0, b["oki"], self.EXTENT[m]["oki"])                  # klax.cpp OKI region (no JSA board)
            for reg, (role, n) in lanes.items():
                assert 2 * n == self.EXTENT[m][role], (m, reg)
                ov[m][reg + "_hi"] = (0, b[role], n)
                ov[m][reg + "_lo"] = (0, b[role] + n, n)
        return ov

    def pre_place(self, segs, g, variant):
        # System 1 tiles: bank b (0-based) plane p offset o -> (b * 6 + p) * 0x8200 + o (planes use 32 KB of 64 KB);
        # unloaded bytes are 0xFF (ROMREGION_ERASEFF; the board inverts every graphics byte), so a fill goes first
        if g["machine"] in self.SYS1:
            ext = self.EXTENT[g["machine"]]["tiles"]
            for s in segs:
                if s["region"] == "tiles":
                    b, pl, o = s["dst"] >> 19, (s["dst"] >> 16) & 7, s["dst"] & 0xFFFF
                    assert pl < 6 and o + s["len"] <= 0x8000, s["name"]
                    s["dst"] = (b * 6 + pl) * self.SYS1_SLOT + o
            segs = [dict(name=None, crc=None, fill=0xFF, src=0, dst=0, len=ext, region="tiles", rsize=ext)] + segs
        # Skull & Crossbones: the sprite region's unloaded tail (0x170000-0x18FFFF, ROMREGION_ERASE00) and the program
        # lanes' gap (lane 0x30000-0x37FFF = CPU 0x60000-0x6FFFF, reads 0) are explicit 0x00 fills (the store is not
        # cleared between games, and the ROM budget counts every byte the map touches)
        # The sprites' fifth plane (0x140000 on) is placed 0x800 further (SKULL_SKEW) so a tile's plane-4 request does
        # not land on the same tile cache line as its planes 0-3 request (the cache index is address bits 11:3)
        if g["machine"] == "skullxbo":
            k = self.SKULL_SKEW
            for s in segs:
                if s["region"] == "sprites" and s["dst"] >= 0x140000:
                    s["dst"] += k
            segs = segs + [dict(name=None, crc=None, fill=0x00, src=0, dst=0x140000, len=k, region="sprites",
                                rsize=0x190000),
                           dict(name=None, crc=None, fill=0x00, src=0, dst=0x170000 + k,
                                len=self.EXTENT["skullxbo"]["obj"] - 0x170000 - k, region="sprites", rsize=0x190000)] + \
                   [dict(name=None, crc=None, fill=0x00, src=0, dst=0x30000, len=0x8000, region=r, rsize=0x40000)
                    for r in ("maincpu_hi", "maincpu_lo")]
        # guts playfield tiles: pf3 / pf7 / pfb / pff are not populated; the 12 loaded 64 KB chunks are packed
        # densely (chunk c -> c - c / 4). The board reads chunk c % 4 == 3 as 0x00 (before the ROMREGION_INVERT).
        if g["machine"] == "guts":
            for s in segs:
                if s["region"] == "tiles":
                    c = s["dst"] >> 16
                    assert c % 4 != 3 and (s["dst"] + s["len"] - 1) >> 16 == c, s["name"]
                    s["dst"] = ((c - c // 4) << 16) | (s["dst"] & 0xFFFF)
        return segs

    def index0(self, segs, g, variant):
        b = self.bases(g["machine"])
        tail = [variant[1]]
        for r in self.ROLES:
            p = b[r] >> 12 if r in b else 0xFFFF
            tail += [p & 0xFF, p >> 8]
        if g["machine"] in self.SYS1:
            body = re.search(r'ROM_START\(\s*%s\s*\)(.*?)ROM_END' % g["name"], self.src, re.S).group(1)
            size = lambda r: int(re.search(r'ROM_REGION\(\s*(0x[0-9a-fA-F]+)\s*,\s*"%s"' % r, body).group(1), 16)
            mode, flags = self.SYS1[g["machine"]]
            tail += [size("tiles") // 0x80000, mode, flags | (8 if size("alpha") == 0x4000 else 0)]
        return segs, tail

    def games(self):
        # System 1: a game whose MAME parent is the BIOS root is a parent in the release layout (own folder, series,
        # <parent>); build_rom.py reads parse_games(), so the sim still finds the BIOS through the parent chain
        gs = super().games()
        for g in gs.values():
            if g["parent"] == "atarisy1":
                g["parent"] = None
        return gs

    def mra(self, g, games, with_art=False):
        # System 1: the BIOS chips live in the BIOS root's zip (atarisy1.zip), which the set / parent pair does not name
        x = super().mra(g, games, with_art)
        if g["machine"] in self.SYS1:
            x = re.sub(r'zip="([^"]*)"', lambda m: f'zip="{m.group(1)}|atarisy1.zip"', x)
            for (st, old), new in self.SYS1_PART_NAME.items():
                if st == g["name"]:
                    x = x.replace(f'name="{old}"', f'name="{new}"')
        # a bare "&" in a title (Skull & Crossbones) is not valid XML: escape it (the engine writes titles verbatim)
        x = re.sub(r'&(?!amp;|lt;|gt;|quot;|apos;|#)', '&amp;', x)
        return x

    # indytempc's cartridge BIOS chip 136032.116 has the CRC of the LSI BIOS chip 136032.114.j11; merged sets keep it once,
    # in atarisy1.zip under the BIOS name, so the MRA names it that way (same CRC, same bytes)
    SYS1_PART_NAME = {("indytempc", "136032.116"): "136032.114.j11"}

    def parse_roms(self, setname, src=None):
        # System 1: the set's BIOS (ROM_DEFAULT_BIOS, else the first ROM_SYSTEM_BIOS) as plain loads; the other BIOS
        # options' ROMX_LOADs and the ROM_SYSTEM_BIOS / ROM_DEFAULT_BIOS lines dropped
        src = src or self.src
        m = re.search(r'ROM_START\(\s*%s\s*\)(.*?)ROM_END' % re.escape(setname), src, re.S)
        if m and "ROMX_LOAD" in m.group(1):
            body = m.group(1)
            names = re.findall(r'ROM_SYSTEM_BIOS\(\s*(\d+)\s*,\s*"([^"]+)"', body)
            d = re.search(r'ROM_DEFAULT_BIOS\(\s*"([^"]+)"\s*\)', body)
            sel = next(int(i) for i, n in names if n == d.group(1)) if d else int(names[0][0])

            def bios(x):
                if int(x.group(5)) != sel:
                    return "\n"
                op = "ROM_LOAD16_BYTE" if x.group(6) else "ROM_LOAD"
                return f"\n{op}( {x.group(1)}, {x.group(2)}, {x.group(3)}, {x.group(4)} )\n"
            body = re.sub(r'ROMX_LOAD\(\s*("[^"]+")\s*,\s*(0x[0-9a-fA-F]+)\s*,\s*(0x[0-9a-fA-F]+)\s*,\s*(CRC\([0-9a-fA-F]+\))'
                          r'[^,]*,\s*ROM_BIOS\(\s*(\d+)\s*\)\s*(\|\s*ROM_SKIP\(\s*1\s*\))?\s*\)', bios, body)
            body = re.sub(r'ROM_(SYSTEM|DEFAULT)_BIOS\([^)]*\)', "\n", body)
            src = src[:m.start(1)] + body + src[m.end(1):]
        # eprom / eprom2: "extra" ROM_COPYs maincpu 0x60000-0x7ffff (a ROM_LOAD16_BYTE region, which the engine's
        # ROM_COPY can't source). The board reads that window from the maincpu region instead, so the copy is dropped.
        src = re.sub(r'ROM_COPY\(\s*"maincpu",\s*0x60000,\s*0x60000,\s*0x20000\s*\)', '', src or self.src)
        return super().parse_roms(setname, src)


if __name__ == "__main__":
    Core().main(sys.argv)
