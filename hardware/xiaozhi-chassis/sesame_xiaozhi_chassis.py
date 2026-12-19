"""
Sesame-Xiaozhi Quadruped Robot — v3 Cute Sesame-Cat Replica Edition
Parametric CAD model in build123d (exports STEP and STL for 3D printing).

Key Design Features (faithful to original Sesame-Robot Top-Cover-Cat aesthetic):
- Tapered Boat-Hull Underbelly (Z=0..11.0 mm) + Rounded MG90S Servo Wings (Z=11.0..28.0 mm):
    Centered 39.0 x 76.0 x 26.0 mm 7.4V LiPo battery bay (X=0, Y=0)
    Stepped 5x7 cm perfboard deck (51.0 x 71.0 mm) at Z=28.0 mm directly above battery
    Servo wing top sits flush at Z=28.0 mm right beneath the Cat Top Cover (no tall collar!)
    5.5 mm lateral standoff (servo shaft X=+-41.5 mm) keeps >1.34 mm clearance for L1~R4 hips
- Cute Lofted Sesame-Cat Top Cover (local Z=0..40.0 mm, world Z=28.0..68.0 mm, + Ears to 78.5 mm):
    14-degree tilted front face with flush 1.54" ST7789 (240x240) rounded window
    Smooth pillowed crown & R11.5 mm rounded rear back curving into a flat top touch/acoustic deck
    Symmetric plump rounded cat ears with recessed inner-ear triangles (classic Sesame silhouette)
- Integrated 1.54" ST7789 240x240 IPS SPI Display (PCB 43.72 x 32.00 mm, AA 27.72 x 27.72 mm):
    Tilted internal cradle + 4x 2.0 mm standoffs + strictly blind M2 pilot holes
- Top Crown Acoustic & Capacitive Touch Suite (Y=+19.5 down to -19.0):
    Forehead INMP441 bottom-port MEMS mount (Ø3.0 mm port + Ø14.8 mm collar + Ø5.6 mm seal ring)
    Acoustic isolation baffle rib (4.5 mm tall) isolating mic from rear speaker
    Top-center TTP223 hidden capacitive touch pocket (1.2 mm intact PLA wall + Ø12/10.2 mm ring)
    Rear 8-ohm 3W cavity speaker cradle (2030: 30 x 20 mm) + 7 stadium grille slots
- Rear I/O Panel (vertical rear wall Z=0..28.5):
    KCD1 rocker switch cutout (13.2 x 19.6 mm) + PH2.0 pull-out slot (8.8 x 6.6 mm + zip-tie bar)
    + USB-C rounded slot (12.5 x 8.0 mm)

Usage:
    pip install build123d
    python3 sesame_xiaozhi_chassis.py
"""

import math
from pathlib import Path

from build123d import (
    Align,
    BuildPart,
    BuildSketch,
    Box,
    Circle,
    Compound,
    Cylinder,
    Location,
    Locations,
    Mode,
    Plane,
    Polygon,
    RectangleRounded,
    SlotOverall,
    export_step,
    export_stl,
    extrude,
    loft,
)

# =============================================================================
# 1. PARAMETRIC DIMENSIONS (all in mm — tweak freely)
# =============================================================================

# --- Battery Bay (dead-center X=0, Y=0) ---
BAT_W = 39.0          # X inner width
BAT_L = 76.0          # Y inner length
BAT_D = 26.0          # Z inner depth
FLOOR_T = 2.0         # Bottom floor thickness

# --- 5x7 cm Perfboard Deck (starts directly above battery bay at Z=28.0 mm) ---
PERF_W = 50.0         # Nominal perfboard width (X)
PERF_L = 70.0         # Nominal perfboard length (Y)
PERF_CLEAR = 1.0      # Total clearance (+0.5 mm per side)
TRAY_W = PERF_W + PERF_CLEAR   # 51.0 mm inner width
TRAY_L = PERF_L + PERF_CLEAR   # 71.0 mm inner length
PERF_HOLE_DX = 44.0   # Standard 5x7cm perfboard corner hole X pitch
PERF_HOLE_DY = 64.0   # Standard 5x7cm perfboard corner hole Y pitch
M2_PILOT_R = 0.85     # M2 self-tapping pilot hole radius (Ø1.7 mm for PLA)

# --- Base Chassis (Sleek Tapered Underbelly + Rounded Servo Wings) ---
BODY_W = 60.0         # Central body outer width (X: -30.0 .. +30.0)
BODY_L = 86.0         # Central body outer length (Y: -43.0 .. +43.0)
BODY_CORNER_R = 6.0   # Soft rounded corners (matches Sesame aesthetic)
UNDERBELLY_H = 11.0   # Tapered boat-hull lower skirt Z=0..11.0 mm
BELLY_BOT_W = 48.0    # Bottom tapered width (clears 39 mm battery with 4.5 mm/side)
BELLY_BOT_L = 81.0    # Bottom tapered length (clears 76 mm battery with 2.5 mm/end)
SERVO_WING_H = 17.0   # Midsection & servo wings Z=11.0..28.0 mm
DECK_Z = UNDERBELLY_H + SERVO_WING_H  # 28.0 mm (flush seam with Cat Top Cover!)

COVER_WALL = 2.4      # Top cover wall thickness
COVER_CLEAR = 0.30    # Mating clearance per side on rabbet tenon
RABBET_H = 3.5        # Overlap height (base Z=28.0..31.5; cover local Z=0..3.5)
BASE_TOTAL_H = DECK_Z + RABBET_H      # 31.5 mm

TENON_W = BODY_W - 2.0 * (COVER_WALL + COVER_CLEAR)     # 54.6 mm
TENON_L = BODY_L - 2.0 * (COVER_WALL + COVER_CLEAR)     # 80.6 mm
TENON_R = max(0.5, BODY_CORNER_R - (COVER_WALL + COVER_CLEAR))  # 3.3 mm

# --- Side M2 Cover Fasteners (flat spotface seats across corner tangent) ---
COVER_SCREW_Y = 37.2          # +0.85 mm solid wall to perfboard tray (Y=35.5)
COVER_SCREW_Z_LOCAL = RABBET_H / 2.0  # 1.75 mm (world Z=29.75 mm)
COVER_SCREW_PILOT_DEPTH = 6.0 # Clears battery bay (X=+-19.5) by 1.8 mm; fits M2x6/M2x8
COVER_SPOTFACE_W = 4.6        # Flat vertical seat width for Ø3.8~4.0 mm M2 head
COVER_SPOTFACE_D = 0.75       # Flat vertical plane at |X|=29.25 mm (leaves 1.65 mm wall)

# --- MG90S Hip Servo Wings (symmetric around X=0, Y=0) ---
SERVO_W = 12.0        # MG90S body width
SERVO_L = 23.2        # Pocket Y length (22.8 mm + 0.4 mm clearance)
SERVO_Y_OFFSET = 20.0 # Center of front/rear servo pockets (Y = +-20.0)
SERVO_HOLE_DY = 27.6  # MG90S ear screw pitch (Y = +-6.2 and +-33.8)
SERVO_STANDOFF = 5.5  # Lateral shelf between body wall (30.0) and servo inner wall (35.5)
SERVO_X_CENTER = BODY_W / 2.0 + SERVO_STANDOFF + SERVO_W / 2.0  # 41.5 mm
TOTAL_W = 2.0 * (SERVO_X_CENTER + SERVO_W / 2.0)                # 95.0 mm
WING_CORNER_R = 8.0   # Plush rounded outer wing corners

# --- Cute Lofted Sesame-Cat Top Cover ---
COVER_TOTAL_H = 40.0  # Main shell height (world Z=28.0..68.0 mm)
COVER_ROOF = 2.6      # Flat crown roof thickness
INNER_H = COVER_TOTAL_H - COVER_ROOF  # 37.4 mm (local Z of inner roof)
FRONT_TILT_DEG = 14.0 # Friendly upward head tilt angle
FRONT_TILT_RAD = math.radians(FRONT_TILT_DEG)
TAN_TILT = math.tan(FRONT_TILT_RAD)
COS_TILT = math.cos(FRONT_TILT_RAD)
SIN_TILT = math.sin(FRONT_TILT_RAD)

REAR_ARC_START_Z = 28.5
REAR_ARC_R = COVER_TOTAL_H - REAR_ARC_START_Z  # 11.5 mm smooth rounded back

# Front tilted face reference plane (origin at outer 1.54" window center)
LCD_FACE_DIST_S = 18.5  # Distance up tilted front face from bend line (Z=3.5, Y=43.0)
LCD_FACE_ORIGIN = (
    0.0,
    BODY_L / 2.0 - LCD_FACE_DIST_S * SIN_TILT,
    RABBET_H + LCD_FACE_DIST_S * COS_TILT,
)
# Right-handed plane: x_dir=(+1,0,0), z_dir=outward normal (0, cos14, sin14)
# -> y_dir = z x x = (0, -sin14, cos14), pointing UP along tilted face
FRONT_PLANE = Plane(
    origin=LCD_FACE_ORIGIN,
    x_dir=(1.0, 0.0, 0.0),
    z_dir=(0.0, COS_TILT, SIN_TILT),
)

# --- 1.54" ST7789 240x240 IPS SPI Display (on 14-deg tilted front face) ---
LCD154_PCB_W = 43.72  # Horizontal PCB width (X)
LCD154_PCB_H = 32.00  # PCB height along tilted face
LCD154_CLEAR = 0.80   # Total cradle clearance (+0.4 mm per side)
LCD154_RECESS_W = LCD154_PCB_W + LCD154_CLEAR  # 44.52 mm
LCD154_RECESS_H = LCD154_PCB_H + LCD154_CLEAR  # 32.80 mm
LCD154_WIN = 28.60    # Square viewing window (AA 27.72 + margin)
LCD154_BEZEL_RECESS = 30.60  # Outer shallow rounded bezel frame
LCD154_BEZEL_R = 2.4  # Cute soft corner radius on outer window frame
LCD154_WIN_R = 1.6    # Soft corner radius on viewing window
LCD154_PCB_SHIFT_X = -2.2    # Shifts PCB left so active display sits centered at X=0
LCD154_HOLE_DX = 38.5        # Mounting hole pitch along X
LCD154_HOLE_DY = 27.0        # Mounting hole pitch along tilted face
LCD154_STANDOFF_D = 2.0      # Boss height matching LCD glass thickness
LCD154_CRADLE_D = 4.6        # Rail depth inward from inner front face
LCD154_BOSS_R = 2.3          # Ø4.6 mm M2 boss outer radius

# --- Cat Ears (perched cleanly on front shoulders, wide clear gap for mic) ---
EAR_OFFSET_X = 14.5          # Symmetric center X
EAR_OFFSET_Y = 23.0          # Perched just behind front brow ridge
EAR_BASE_Z = 36.2            # Embedded 3.8 mm below crown (strictly outside inner cavity)
EAR_HEIGHT = 14.0            # Tips peak at Z ~50.2 mm (world ~78.2 mm)

# --- Forehead INMP441 / I2S Mic (2x mounting holes spaced 13.0 mm apart) ---
MIC_OFFSET_Y = 25.5          # Center forehead between cat ears
MIC_PORT_R = 1.5             # Ø3.0 mm acoustic through-hole
MIC_COUNTERSINK_R = 2.2      # Ø4.4 mm top chamfer/countersink radius
MIC_COUNTERSINK_D = 0.6      # Countersink depth
MIC_HOLE_DX = 13.0           # Two M2 mounting hole pitch along X (+-6.5 mm)
MIC_BOSS_R = 2.4             # Ø4.8 mm boss outer radius
MIC_BOSS_H = 3.2             # Boss height downward from inner roof (Z=34.2..37.4)
MIC_SEAL_OR = 2.8            # Ø5.6 mm inner acoustic seal ring OD
MIC_SEAL_H = 0.6             # Seal ring protrusion downward from inner roof

# --- Acoustic Isolation Baffle Rib ---
BAFFLE_Y = 20.8              # Between mic bosses (+23.1) and touch pocket (+19.5)
BAFFLE_W = 36.0              # Width across curved crown interior
BAFFLE_T = 1.4               # Rib thickness
BAFFLE_H = 4.2               # Rib height downward from inner roof

# --- TTP223 Hidden Top-Center Touch (20x20 mm 4-hole pitch, flush to thin top wall) ---
TTP_OFFSET_Y = 7.0           # Top-center petting zone
TTP_RECESS_W = 25.0          # Flat PCB seating recess width (fits 24x24 / 25x25 mm boards)
TTP_RECESS_L = 25.0          # Flat PCB seating recess length
TTP_HOLE_DX = 20.0           # 4x PCB locating hole X pitch (+-10.0 mm)
TTP_HOLE_DY = 20.0           # 4x PCB locating hole Y pitch (+-10.0 mm)
TTP_PIN_R = 0.9              # Ø1.8 mm locating pins (fit M2/M2.5/M3 holes)
TTP_PIN_H = 2.8              # Pin length downward from recess ceiling
TTP_REMAINING_WALL = 1.2     # Intact PLA sensing wall (no air gap, zero top hole!)
TTP_CLAMP_BOSS_DX = 32.4     # Outer M2 clamp boss pitch (+-16.2 mm, clears 25mm pocket)
TTP_CLAMP_BOSS_R = 2.8       # Ø5.6 mm clamp boss outer radius
TTP_CLAMP_BOSS_H = 3.0       # Clamp boss height downward from inner roof (Z=34.4..37.4)
TTP_RING_OR = 7.5            # Ø15.0 mm subtle outer engraved touch ring OD
TTP_RING_IR = 6.6            # Ø13.2 mm subtle outer engraved touch ring ID
TTP_RING_DEPTH = 0.30        # Shallow indicator groove depth on top exterior

# --- Rear Ø28 mm Round Speaker (4-point diagonal snap-fit clips + concentric grille) ---
SPK_OFFSET_Y = -21.5         # Rear half of flat crown (clears touch pocket & rear arc)
SPK_DIAMETER = 28.0          # Nominal round speaker outer diameter
SPK_INNER_R = 14.1           # Snug 28.2 mm snap circle inner radius
SPK_CLIP_W = 4.6             # Clip tangential width
SPK_CLIP_T = 1.6             # Clip radial thickness
SPK_CLIP_H = 6.8             # Clip height downward from inner roof (Z=30.6..37.4)
SPK_CLIP_BEAD = 0.55         # Gentle inward retention lip at bottom tip
SPK_CLIP_ANGLES = (45.0, 135.0, 225.0, 315.0)  # Diagonal 4-point snap positions

# --- Rear Panel I/O (vertical rear wall local Z=0..28.5, Y=-43.0) ---
SWITCH_W = 13.2              # KCD1 rocker switch width
SWITCH_H = 19.6              # KCD1 rocker switch height
SWITCH_X = -15.0             # Left-rear placement
SWITCH_Z_LOCAL = 15.0        # Spans local Z=5.2..24.8 (cleanly inside vertical rear wall)

USBC_W = 12.5                # USB-C port access width
USBC_H = 8.0                 # USB-C port access height
USBC_X = 12.0                # Right-rear placement
USBC_Z_LOCAL = 13.5          # World Z=41.5 mm (13.5 mm above perfboard deck Z=28.0)

# --- Rear PH2.0 Pull-Out Charging Slot + Internal Zip-Tie Anchor (Option B) ---
PH2_W = 8.8                  # Rounded pull-out slot width (fits 2-pin PH2.0 plug easily)
PH2_H = 6.6                  # Rounded pull-out slot height
PH2_R = 2.6                  # Smooth corner radius to prevent wire insulation wear
PH2_X = -1.3                 # Centered between switch (-8.4) and USB-C (+5.75)
PH2_Z_LOCAL = 13.5           # Aligned horizontally with USB-C port
PH2_BEVEL_DEPTH = 0.6        # Gentle outer rim recess to soften exit edge
PH2_ANCHOR_Z_BOT = 20.5      # Zip-tie strain-relief bridge above PH2.0 slot (clears rabbet & arc)
PH2_ANCHOR_H = 3.0           # Bridge height (Z=20.5..23.5 mm)
PH2_ANCHOR_BAR_T = 2.0       # Crossbar thickness in Y
PH2_ANCHOR_GAP_Y = 2.2       # Zip-tie thread gap between rear wall and crossbar


# =============================================================================
# 2. GEOMETRY HELPERS
# =============================================================================

def safe_r(w, h, r):
    return max(0.5, min(r, w / 2.0 - 0.5, h / 2.0 - 0.5))


def build_cover_profiles():
    """Return list of (z, x_w, y_min, y_max, r) defining the smooth Sesame-Cat profile."""
    y_front_0 = BODY_L / 2.0      # +43.0
    y_rear_0 = -BODY_L / 2.0      # -43.0

    y_front_285 = y_front_0 - (REAR_ARC_START_Z - RABBET_H) * TAN_TILT  # 36.767
    y_front_360 = y_front_0 - (36.0 - RABBET_H) * TAN_TILT              # 34.897

    def rear_y(z):
        if z <= REAR_ARC_START_Z:
            return y_rear_0
        dz = min(REAR_ARC_R, z - REAR_ARC_START_Z)
        return y_rear_0 + REAR_ARC_R * (1.0 - math.sqrt(max(0.0, 1.0 - (dz / REAR_ARC_R) ** 2)))

    profiles = [
        (0.0,               BODY_W, y_rear_0,     y_front_0,   BODY_CORNER_R),
        (RABBET_H,          BODY_W, y_rear_0,     y_front_0,   BODY_CORNER_R),
        (REAR_ARC_START_Z,  56.9,   rear_y(28.5), y_front_285, 6.5),
        (36.0,              56.0,   rear_y(36.0), y_front_360, 7.2),
    ]

    # Smooth quarter-circle pillow crown arc from Z=36.0 to Z=40.0
    for t in (0.25, 0.50, 0.75, 1.00):
        ang = t * (math.pi / 2.0)
        z = 36.0 + 4.0 * math.sin(ang)
        k = 1.0 - math.cos(ang)
        x_w = 56.0 - 12.0 * k          # 56.0 -> 44.0 mm
        y_max = y_front_360 - 4.0 * k  # 34.90 -> 30.90 mm
        y_min = rear_y(z)              # smoothly continues to -31.50 mm
        r = 7.2 + 1.8 * k              # 7.2 -> 9.0 mm
        profiles.append((z, x_w, y_min, y_max, r))

    return profiles


def make_profile_sketch(z, x_w, y_min, y_max, r):
    h = y_max - y_min
    cy = 0.5 * (y_min + y_max)
    rr = safe_r(x_w, h, r)
    with BuildSketch(Plane.XY.offset(z)) as sk:
        with Locations((0.0, cy)):
            RectangleRounded(x_w, h, rr)
    return sk.sketch


def build_cat_ear(side=1.0):
    """Build one plump rounded Sesame-Cat ear with shallow inner-ear triangular recess."""
    # Ear local space: origin at ear base center, Z=up along ear, +Y=front, +X=right
    with BuildPart() as ear:
        with BuildSketch(Plane.XY.offset(0.0)):
            RectangleRounded(12.8, 6.4, 2.8)
        with BuildSketch(Plane.XY.offset(6.8)):
            with Locations((side * 0.6, -0.8)):
                RectangleRounded(8.6, 5.0, 2.1)
        with BuildSketch(Plane.XY.offset(EAR_HEIGHT - 1.2)):
            with Locations((side * 1.1, -1.5)):
                RectangleRounded(4.2, 3.2, 1.4)
        with BuildSketch(Plane.XY.offset(EAR_HEIGHT)):
            with Locations((side * 1.2, -1.6)):
                RectangleRounded(2.4, 2.0, 0.8)
        loft(ruled=True)

        # Cute shallow recessed inner-ear triangle facing forward (+Y)
        inner_plane = Plane(
            origin=(side * 0.5, 2.4, 5.2),
            x_dir=(1.0, 0.0, 0.0),
            z_dir=(0.0, 1.0, 0.14),
        )
        with BuildSketch(inner_plane):
            Polygon(
                (-3.0, -2.0),
                (3.0, -2.0),
                (side * 0.5, 5.0),
            )
        extrude(amount=-1.4, mode=Mode.SUBTRACT)

        # Slight outward tilt (10 deg) & backward tilt matching head face
        ear.part = ear.part.moved(
            Location(
                (side * EAR_OFFSET_X, EAR_OFFSET_Y, EAR_BASE_Z),
                (-10.0, side * 10.0, 0.0),
            )
        )
    return ear.part


# =============================================================================
# 3. BUILD BASE CHASSIS (Tapered Underbelly + Rounded Servo Wings + Rabbet)
# =============================================================================

def build_base_chassis():
    with BuildPart() as base:
        # 3.1 Tapered boat-hull underbelly (Z=0..11.0 mm)
        with BuildSketch(Plane.XY):
            RectangleRounded(BELLY_BOT_W, BELLY_BOT_L, BODY_CORNER_R)
        with BuildSketch(Plane.XY.offset(UNDERBELLY_H)):
            RectangleRounded(BODY_W, BODY_L, BODY_CORNER_R)
        loft(ruled=True)

        # 3.2 Central midsection (Z=11.0..28.0 mm)
        with BuildSketch(Plane.XY.offset(UNDERBELLY_H)):
            RectangleRounded(BODY_W, BODY_L, BODY_CORNER_R)
        extrude(amount=SERVO_WING_H)

        # 3.3 Rounded symmetric MG90S servo wings (95.0 x 86.0 mm, Z=11.0..28.0 mm)
        with BuildSketch(Plane.XY.offset(UNDERBELLY_H)):
            RectangleRounded(TOTAL_W, BODY_L, WING_CORNER_R)
        extrude(amount=SERVO_WING_H)

        # 3.4 Upper rabbet tenon (54.6 x 80.6 x 3.5 mm at Z=28.0..31.5 mm)
        with BuildSketch(Plane.XY.offset(DECK_Z)):
            RectangleRounded(TENON_W, TENON_L, TENON_R)
        extrude(amount=RABBET_H)

        # 3.5 Centered battery compartment (39.0 x 76.0 mm, floor=2.0 mm)
        with Locations((0, 0, FLOOR_T)):
            Box(
                BAT_W,
                BAT_L,
                BAT_D + RABBET_H + 2.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # 3.6 Upper 5x7 cm perfboard deck (51.0 x 71.0 mm, starts at Z=28.0 mm)
        with Locations((0, 0, DECK_Z)):
            Box(
                TRAY_W,
                TRAY_L,
                RABBET_H + 2.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # 3.7 Rear perfboard-edge battery-lead relief slot (stays inside Y=-38.5)
        with Locations((0, -36.5, DECK_Z - 2.0)):
            Box(
                14.0,
                4.0,
                RABBET_H + 4.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # 3.8 4x MG90S hip servo pockets (open on outer edge, inner wall at |X|=35.5)
        pocket_w = SERVO_W + 0.6
        pocket_x_center = BODY_W / 2.0 + SERVO_STANDOFF + pocket_w / 2.0  # 41.8 mm
        with Locations(
            (pocket_x_center, SERVO_Y_OFFSET, UNDERBELLY_H - 1.0),
            (pocket_x_center, -SERVO_Y_OFFSET, UNDERBELLY_H - 1.0),
            (-pocket_x_center, SERVO_Y_OFFSET, UNDERBELLY_H - 1.0),
            (-pocket_x_center, -SERVO_Y_OFFSET, UNDERBELLY_H - 1.0),
        ):
            Box(
                pocket_w,
                SERVO_L,
                SERVO_WING_H + 2.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # 3.9 2x side servo-wire routing slots in wings between front & rear pockets
        wing_slot_x = BODY_W / 2.0 + SERVO_STANDOFF + 6.5  # Inner face at |X|=35.5
        with Locations(
            (wing_slot_x, 0, UNDERBELLY_H - 1.0),
            (-wing_slot_x, 0, UNDERBELLY_H - 1.0),
        ):
            Box(
                13.0,
                4.0,
                SERVO_WING_H + 2.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # 3.10 2x upper side servo-cable entry notches across base rabbet into perfboard tray
        for sx in (-26.5, 26.5):
            with Locations((sx, 0, DECK_Z)):
                Box(
                    4.0,
                    10.0,
                    RABBET_H + 1.5,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                    mode=Mode.SUBTRACT,
                )

        # 3.11 8x M2 self-tapping pilot holes for 4x MG90S servos
        servo_hole_ys = [
            SERVO_Y_OFFSET + SERVO_HOLE_DY / 2.0,
            SERVO_Y_OFFSET - SERVO_HOLE_DY / 2.0,
            -SERVO_Y_OFFSET + SERVO_HOLE_DY / 2.0,
            -SERVO_Y_OFFSET - SERVO_HOLE_DY / 2.0,
        ]
        hole_pts = [
            (sx, sy, DECK_Z)
            for sx in (-SERVO_X_CENTER, SERVO_X_CENTER)
            for sy in servo_hole_ys
        ]
        with Locations(hole_pts):
            Cylinder(
                radius=M2_PILOT_R,
                height=10.0,
                align=(Align.CENTER, Align.CENTER, Align.MAX),
                mode=Mode.SUBTRACT,
            )

        # 3.12 4x M2 mounting holes on the perfboard support shelf (44 x 64 mm pitch)
        with Locations(
            (PERF_HOLE_DX / 2.0, PERF_HOLE_DY / 2.0, DECK_Z),
            (PERF_HOLE_DX / 2.0, -PERF_HOLE_DY / 2.0, DECK_Z),
            (-PERF_HOLE_DX / 2.0, PERF_HOLE_DY / 2.0, DECK_Z),
            (-PERF_HOLE_DX / 2.0, -PERF_HOLE_DY / 2.0, DECK_Z),
        ):
            Cylinder(
                radius=M2_PILOT_R,
                height=6.0,
                align=(Align.CENTER, Align.CENTER, Align.MAX),
                mode=Mode.SUBTRACT,
            )

        # 3.13 4x side M2 pilot holes in solid corner bosses of rabbet tenon
        cover_screw_z = DECK_Z + COVER_SCREW_Z_LOCAL  # 29.75 mm
        for sign in (-1.0, 1.0):
            cx = sign * (TENON_W / 2.0 - COVER_SCREW_PILOT_DEPTH / 2.0 + 0.25)
            for sy in (-COVER_SCREW_Y, COVER_SCREW_Y):
                with Locations((cx, sy, cover_screw_z)):
                    Cylinder(
                        radius=M2_PILOT_R,
                        height=COVER_SCREW_PILOT_DEPTH + 0.5,
                        rotation=(0, 90, 0),
                        mode=Mode.SUBTRACT,
                    )

    return base.part


# =============================================================================
# 4. BUILD CUTE SESAME-CAT TOP COVER
# =============================================================================

def build_top_cover():
    profiles = build_cover_profiles()

    # Build outer lofted solid
    with BuildPart() as cover:
        outer_sks = [make_profile_sketch(z, xw, ym, yx, r) for (z, xw, ym, yx, r) in profiles]
        loft(outer_sks, ruled=True)

        # Build matching uniform-wall inner cavity loft (ends at INNER_H=37.4 mm)
        inner_sks = []
        front_inset = COVER_WALL / COS_TILT  # exact perpendicular offset on 14-deg face
        for (z, xw, ym, yx, r) in profiles:
            if z > INNER_H + 0.01:
                continue
            xw_i = xw - 2.0 * COVER_WALL
            ym_i = ym + COVER_WALL
            yx_i = yx - (COVER_WALL if z <= RABBET_H + 0.01 else front_inset)
            r_i = safe_r(xw_i, yx_i - ym_i, max(1.5, r - COVER_WALL))
            inner_sks.append(make_profile_sketch(z, xw_i, ym_i, yx_i, r_i))

        # Cap inner cavity cleanly at INNER_H=37.4 mm by interpolating crown section at 37.4
        ang_in = math.asin(min(1.0, (INNER_H - 36.0) / 4.0))
        k_in = 1.0 - math.cos(ang_in)
        xw_top = (56.0 - 12.0 * k_in) - 2.0 * COVER_WALL
        dz_top = INNER_H - REAR_ARC_START_Z
        ym_top = (-BODY_L / 2.0 + REAR_ARC_R * (1.0 - math.sqrt(max(0.0, 1.0 - (dz_top / REAR_ARC_R) ** 2)))) + COVER_WALL
        yx_top = ((BODY_L / 2.0 - (36.0 - RABBET_H) * TAN_TILT) - 4.0 * k_in) - front_inset
        r_top = safe_r(xw_top, yx_top - ym_top, max(1.5, (7.2 + 1.8 * k_in) - COVER_WALL))
        inner_sks.append(make_profile_sketch(INNER_H, xw_top, ym_top, yx_top, r_top))

        # Use a clean negative loft inside a temporary part so subtraction is robust
        with BuildPart(mode=Mode.SUBTRACT) as cavity:
            loft(inner_sks, ruled=True)

        # ---------------------------------------------------------------------
        # 4.1 ADD PLUMP ROUNDED CAT EARS (fused onto brow shoulders)
        # ---------------------------------------------------------------------
        for side in (-1.0, 1.0):
            ear_part = build_cat_ear(side=side)
            cover.part = cover.part + ear_part

        # ---------------------------------------------------------------------
        # 4.2 ADD 1.54" TILTED LCD CRADLE & BOSSES (embedded 0.5 mm into wall)
        # ---------------------------------------------------------------------
        in_front = FRONT_PLANE.offset(-COVER_WALL + 0.5)

        lcd_x_l = LCD154_PCB_SHIFT_X - LCD154_RECESS_W / 2.0   # -24.46
        lcd_x_r = LCD154_PCB_SHIFT_X + LCD154_RECESS_W / 2.0   # +20.06
        lcd_y_b = -LCD154_RECESS_H / 2.0                       # -16.40
        lcd_y_t = +LCD154_RECESS_H / 2.0                       # +16.40

        # Side, top, and shallow bottom cradle rails (built inward along -Z of in_front)
        with BuildSketch(in_front):
            # Left vertical rail
            with Locations((lcd_x_l - 0.8, 0.0)):
                RectangleRounded(1.6, LCD154_RECESS_H + 2.4, 0.4)
            # Right vertical rail
            with Locations((lcd_x_r + 0.8, 0.0)):
                RectangleRounded(1.6, LCD154_RECESS_H + 2.4, 0.4)
            # Top horizontal rail
            with Locations((LCD154_PCB_SHIFT_X, lcd_y_t + 0.7)):
                RectangleRounded(LCD154_RECESS_W + 3.2, 1.4, 0.4)
        extrude(amount=-(LCD154_CRADLE_D + 0.5))

        # Shallow bottom lip for clean support-free printability
        with BuildSketch(in_front):
            with Locations((LCD154_PCB_SHIFT_X, lcd_y_b - 0.7)):
                RectangleRounded(LCD154_RECESS_W + 3.2, 1.4, 0.4)
        extrude(amount=-(2.2 + 0.5))

        # 4x M2 standoff bosses (height 2.0 mm inward from inner front wall)
        with BuildSketch(in_front):
            for hx in (
                LCD154_PCB_SHIFT_X - LCD154_HOLE_DX / 2.0,
                LCD154_PCB_SHIFT_X + LCD154_HOLE_DX / 2.0,
            ):
                for hy in (-LCD154_HOLE_DY / 2.0, LCD154_HOLE_DY / 2.0):
                    with Locations((hx, hy)):
                        Circle(LCD154_BOSS_R)
        extrude(amount=-(LCD154_STANDOFF_D + 0.5))

        # Trim any internal rail overhang cleanly above the base rabbet tenon (Z <= 3.65)
        with BuildSketch(Plane.XY.offset(-0.1)):
            RectangleRounded(
                TENON_W + 2.0 * COVER_CLEAR,
                TENON_L + 2.0 * COVER_CLEAR,
                TENON_R + COVER_CLEAR,
            )
        extrude(amount=RABBET_H + 0.25, mode=Mode.SUBTRACT)

        # ---------------------------------------------------------------------
        # 4.3 ADD TOP-CROWN INTERNAL MOUNTS (13mm Mic, Baffle, 20x20 Touch, Ø28 Speaker)
        # ---------------------------------------------------------------------
        # Forehead Mic: 2x M2 bosses spaced 13.0 mm apart (+-6.5 mm) + seal ring
        for mx in (-MIC_HOLE_DX / 2.0, MIC_HOLE_DX / 2.0):
            with Locations((mx, MIC_OFFSET_Y, INNER_H - MIC_BOSS_H)):
                Cylinder(
                    radius=MIC_BOSS_R,
                    height=MIC_BOSS_H + 0.5,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )
        with Locations((0, MIC_OFFSET_Y, INNER_H - MIC_SEAL_H)):
            Cylinder(
                radius=MIC_SEAL_OR,
                height=MIC_SEAL_H + 0.5,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )

        # Acoustic isolation baffle rib between mic and touch/speaker zone
        with Locations((0, BAFFLE_Y, INNER_H - BAFFLE_H)):
            Box(
                BAFFLE_W,
                BAFFLE_T,
                BAFFLE_H + 0.5,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )

        # Touch module: 2x outer M2 clamp bosses (for separate press-plate clamp)
        for tx in (-TTP_CLAMP_BOSS_DX / 2.0, TTP_CLAMP_BOSS_DX / 2.0):
            with Locations((tx, TTP_OFFSET_Y, INNER_H - TTP_CLAMP_BOSS_H)):
                Cylinder(
                    radius=TTP_CLAMP_BOSS_R,
                    height=TTP_CLAMP_BOSS_H + 0.5,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )

        # Rear Ø28 mm Round Speaker: 4x diagonal elastic snap-fit clips (45/135/225/315 deg)
        for deg in SPK_CLIP_ANGLES:
            rad = math.radians(deg)
            ux, uy = math.cos(rad), math.sin(rad)
            # Main clip arm (inner face at R = SPK_INNER_R = 14.1 mm)
            arm_r = SPK_INNER_R + SPK_CLIP_T / 2.0
            with Locations((ux * arm_r, SPK_OFFSET_Y + uy * arm_r, INNER_H - SPK_CLIP_H)):
                Box(
                    SPK_CLIP_T,
                    SPK_CLIP_W,
                    SPK_CLIP_H + 0.5,
                    rotation=(0, 0, deg),
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )
            # Gentle inward retention bead at bottom tip (0.55 mm lip, 1.2 mm tall)
            bead_r = SPK_INNER_R - SPK_CLIP_BEAD / 2.0 + 0.1
            with Locations((ux * bead_r, SPK_OFFSET_Y + uy * bead_r, INNER_H - SPK_CLIP_H)):
                Box(
                    SPK_CLIP_BEAD + 0.2,
                    SPK_CLIP_W,
                    1.2,
                    rotation=(0, 0, deg),
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )

        # ---------------------------------------------------------------------
        # 4.4 SUBTRACT POCKETS, BLIND HOLES, AND ACOUSTIC OPENINGS
        # ---------------------------------------------------------------------
        # Mic center acoustic port (Ø3.0 mm) + top chamfer (Ø4.4 x 0.6 mm)
        with Locations((0, MIC_OFFSET_Y, COVER_TOTAL_H + 0.5)):
            Cylinder(
                radius=MIC_PORT_R,
                height=COVER_ROOF + MIC_SEAL_H + 1.5,
                align=(Align.CENTER, Align.CENTER, Align.MAX),
                mode=Mode.SUBTRACT,
            )
            Cylinder(
                radius=MIC_COUNTERSINK_R,
                height=MIC_COUNTERSINK_D + 0.5,
                align=(Align.CENTER, Align.CENTER, Align.MAX),
                mode=Mode.SUBTRACT,
            )
        # Mic 2x strictly BLIND M2 pilot holes (stop at Z=38.6 mm -> 1.4 mm solid top roof!)
        for mx in (-MIC_HOLE_DX / 2.0, MIC_HOLE_DX / 2.0):
            with Locations((mx, MIC_OFFSET_Y, INNER_H - MIC_BOSS_H - 0.3)):
                Cylinder(
                    radius=M2_PILOT_R,
                    height=MIC_BOSS_H + 1.5,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                    mode=Mode.SUBTRACT,
                )

        # Touch module flush pocket upward into roof (leaves exact 1.2 mm intact PLA wall!)
        ttp_ceiling = COVER_TOTAL_H - TTP_REMAINING_WALL  # 38.8 mm
        with Locations((0, TTP_OFFSET_Y, INNER_H - 0.5)):
            Box(
                TTP_RECESS_W,
                TTP_RECESS_L,
                ttp_ceiling - (INNER_H - 0.5),
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )
        # Add 4x Ø1.8 mm locating pins at exact 20x20 mm pitch AFTER cutting pocket
        for px in (-TTP_HOLE_DX / 2.0, TTP_HOLE_DX / 2.0):
            for py in (-TTP_HOLE_DY / 2.0, TTP_HOLE_DY / 2.0):
                with Locations((px, TTP_OFFSET_Y + py, ttp_ceiling - TTP_PIN_H)):
                    Cylinder(
                        radius=TTP_PIN_R,
                        height=TTP_PIN_H + 0.5,
                        align=(Align.CENTER, Align.CENTER, Align.MIN),
                    )
        # 2x strictly BLIND M2 pilot holes in outer clamp bosses (stop at Z=38.4 mm -> 1.6 mm roof!)
        for tx in (-TTP_CLAMP_BOSS_DX / 2.0, TTP_CLAMP_BOSS_DX / 2.0):
            with Locations((tx, TTP_OFFSET_Y, INNER_H - TTP_CLAMP_BOSS_H - 0.3)):
                Cylinder(
                    radius=M2_PILOT_R,
                    height=TTP_CLAMP_BOSS_H + 1.3,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                    mode=Mode.SUBTRACT,
                )
        # Subtle engraved top touch ring (0.30 mm deep, non-perforating)
        with BuildSketch(Plane.XY.offset(COVER_TOTAL_H - TTP_RING_DEPTH)):
            with Locations((0, TTP_OFFSET_Y)):
                Circle(TTP_RING_OR)
                Circle(TTP_RING_IR, mode=Mode.SUBTRACT)
        extrude(amount=TTP_RING_DEPTH + 0.5, mode=Mode.SUBTRACT)

        # Rear Ø28 mm speaker concentric circular acoustic grille (flat crown Y=-31.0..-12.0)
        with BuildSketch(Plane.XY.offset(INNER_H - 1.0)):
            with Locations((0.0, SPK_OFFSET_Y)):
                Circle(1.3)
            for i in range(6):
                a = math.radians(i * 60.0)
                with Locations((4.6 * math.cos(a), SPK_OFFSET_Y + 4.6 * math.sin(a))):
                    Circle(1.1)
            for i in range(12):
                a = math.radians(i * 30.0)
                with Locations((8.4 * math.cos(a), SPK_OFFSET_Y + 8.4 * math.sin(a))):
                    Circle(1.1)
        extrude(amount=COVER_ROOF + 2.0, mode=Mode.SUBTRACT)

        # Tilted 1.54" rounded viewing window + shallow outer aesthetic bezel frame
        with BuildSketch(FRONT_PLANE.offset(1.0)):
            RectangleRounded(LCD154_WIN, LCD154_WIN, LCD154_WIN_R)
        extrude(amount=-(COVER_WALL + 3.0), mode=Mode.SUBTRACT)

        with BuildSketch(FRONT_PLANE.offset(1.0)):
            RectangleRounded(LCD154_BEZEL_RECESS, LCD154_BEZEL_RECESS, LCD154_BEZEL_R)
        extrude(amount=-1.6, mode=Mode.SUBTRACT)

        # 4x strictly BLIND M2 pilot holes in tilted LCD bosses (stop at offset=-1.2 mm!)
        with BuildSketch(FRONT_PLANE.offset(-1.2)):
            for hx in (
                LCD154_PCB_SHIFT_X - LCD154_HOLE_DX / 2.0,
                LCD154_PCB_SHIFT_X + LCD154_HOLE_DX / 2.0,
            ):
                for hy in (-LCD154_HOLE_DY / 2.0, LCD154_HOLE_DY / 2.0):
                    with Locations((hx, hy)):
                        Circle(M2_PILOT_R)
        extrude(amount=-(COVER_WALL + LCD154_STANDOFF_D - 0.8), mode=Mode.SUBTRACT)

        # Rear I/O panel cutouts (on vertical rear wall Y=-43.0)
        with Locations((SWITCH_X, -BODY_L / 2.0 + COVER_WALL / 2.0, SWITCH_Z_LOCAL)):
            Box(
                SWITCH_W,
                COVER_WALL + 3.0,
                SWITCH_H,
                align=(Align.CENTER, Align.CENTER, Align.CENTER),
                mode=Mode.SUBTRACT,
            )
        # PH2.0 pull-out charging slot (rounded to avoid chafing wire insulation)
        with BuildSketch(Plane.XZ.offset(BODY_L / 2.0 - COVER_WALL - 1.0)):
            with Locations((PH2_X, PH2_Z_LOCAL)):
                RectangleRounded(PH2_W, PH2_H, PH2_R)
        extrude(amount=COVER_WALL + 2.5, mode=Mode.SUBTRACT)
        # Gentle 0.6 mm outer relief bevel around PH2.0 wire exit
        with BuildSketch(Plane.XZ.offset(BODY_L / 2.0 - PH2_BEVEL_DEPTH)):
            with Locations((PH2_X, PH2_Z_LOCAL)):
                RectangleRounded(PH2_W + 1.4, PH2_H + 1.4, PH2_R + 0.4)
        extrude(amount=1.6, mode=Mode.SUBTRACT)

        # USB-C port access cutout
        with BuildSketch(Plane.XZ.offset(BODY_L / 2.0 - COVER_WALL - 1.0)):
            with Locations((USBC_X, USBC_Z_LOCAL)):
                RectangleRounded(USBC_W, USBC_H, 2.5)
        extrude(amount=COVER_WALL + 2.5, mode=Mode.SUBTRACT)

        # Internal zip-tie strain-relief bridge above PH2.0 slot (Y=-40.6 inward, fused 0.5 mm into wall)
        rear_in_y = -BODY_L / 2.0 + COVER_WALL  # -40.6 mm
        leg_depth = PH2_ANCHOR_GAP_Y + PH2_ANCHOR_BAR_T + 0.5  # 4.7 mm
        leg_w = 2.0
        span_inner = 6.0  # pass-through width for 2.5~3.0 mm zip tie
        with Locations(
            (PH2_X - span_inner / 2.0 - leg_w / 2.0, rear_in_y - 0.5, PH2_ANCHOR_Z_BOT),
            (PH2_X + span_inner / 2.0 + leg_w / 2.0, rear_in_y - 0.5, PH2_ANCHOR_Z_BOT),
        ):
            Box(
                leg_w,
                leg_depth,
                PH2_ANCHOR_H,
                align=(Align.CENTER, Align.MIN, Align.MIN),
            )
        with Locations((PH2_X, rear_in_y + PH2_ANCHOR_GAP_Y, PH2_ANCHOR_Z_BOT)):
            Box(
                span_inner + 2.0 * leg_w,
                PH2_ANCHOR_BAR_T,
                PH2_ANCHOR_H,
                align=(Align.CENTER, Align.MIN, Align.MIN),
            )

        # 4x side M2 clearance holes (Ø2.3 mm) + flat spotfaces + 2x side servo cable arches
        spot_r = COVER_SPOTFACE_W / 2.0
        spot_len_x = COVER_SPOTFACE_D + 1.0
        for side in (-1.0, 1.0):
            sx = side * (BODY_W / 2.0 - COVER_WALL / 2.0)
            x_seat = side * (BODY_W / 2.0 - COVER_SPOTFACE_D)
            align_x = Align.MIN if side > 0 else Align.MAX
            for sy in (-COVER_SCREW_Y, COVER_SCREW_Y):
                # Flat vertical M2 screw-head spotface (open bottom Z=0, R2.3 rounded top arch)
                with Locations((x_seat, sy, -0.1)):
                    Box(
                        spot_len_x,
                        COVER_SPOTFACE_W,
                        COVER_SCREW_Z_LOCAL + 0.1,
                        align=(align_x, Align.CENTER, Align.MIN),
                        mode=Mode.SUBTRACT,
                    )
                with Locations((x_seat, sy, COVER_SCREW_Z_LOCAL)):
                    Cylinder(
                        radius=spot_r,
                        height=spot_len_x,
                        rotation=(0, 90, 0),
                        align=(Align.CENTER, Align.CENTER, align_x),
                        mode=Mode.SUBTRACT,
                    )
                with Locations((sx, sy, COVER_SCREW_Z_LOCAL)):
                    Cylinder(
                        radius=1.15,
                        height=COVER_WALL + 2.5,
                        rotation=(0, 90, 0),
                        mode=Mode.SUBTRACT,
                    )
            with Locations((sx, 0, -0.5)):
                Box(
                    COVER_WALL + 2.5,
                    10.0,
                    4.7,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                    mode=Mode.SUBTRACT,
                )

    return cover.part


def build_touch_clamp():
    """
    Separate 2-screw press-plate clamp that bolts to the inner clamp bosses (Z=34.4 mm)
    and uses two 2.8 mm riser ribs at X=+-11.4 mm to press a 1.6 mm touch PCB dead-flat
    against the 1.2 mm intact roof ceiling (Z=38.8 mm) while leaving the center open.
    """
    clamp_w = 37.6
    clamp_l = 18.0
    plate_t = 2.0
    riser_h = 2.8  # bridges Z=34.4 boss face -> Z=37.2 underside of 1.6 mm PCB
    with BuildPart() as clamp:
        with BuildSketch(Plane.XY):
            RectangleRounded(clamp_w, clamp_l, 2.2)
        extrude(amount=plate_t)

        # Two pressure riser ribs along PCB outer left/right edges (clear 20x20 pins at +-10, +-10)
        for rx in (-11.4, 11.4):
            with Locations((rx, 0.0, plate_t)):
                Box(
                    2.0,
                    12.4,
                    riser_h,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )

        # Hollow center window so SMD IC, LED, and 3-pin header pass freely
        with BuildSketch(Plane.XY.offset(-0.5)):
            RectangleRounded(20.6, 12.6, 1.5)
        extrude(amount=plate_t + 1.0, mode=Mode.SUBTRACT)

        # 2x M2 clearance holes (Ø2.4 mm) matching roof bosses (+-16.2 mm)
        for tx in (-TTP_CLAMP_BOSS_DX / 2.0, TTP_CLAMP_BOSS_DX / 2.0):
            with Locations((tx, 0.0, -0.5)):
                Cylinder(
                    radius=1.2,
                    height=plate_t + 1.0,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                    mode=Mode.SUBTRACT,
                )
    return clamp.part


# =============================================================================
# 5. EXPORT STEP + STL
# =============================================================================

if __name__ == "__main__":
    out_dir = Path(__file__).resolve().parent / "out"
    out_dir.mkdir(parents=True, exist_ok=True)

    print("Building v3 Sesame-Cat tapered base chassis...")
    base_part = build_base_chassis()
    export_step(base_part, str(out_dir / "sesame_xiaozhi_base.step"))
    export_stl(base_part, str(out_dir / "sesame_xiaozhi_base.stl"))

    print("Building v3 cute Sesame-Cat top cover (14-deg tilted 1.54\" + cat ears)...")
    cover_part = build_top_cover()
    export_step(cover_part, str(out_dir / "sesame_xiaozhi_top_cover.step"))
    export_stl(cover_part, str(out_dir / "sesame_xiaozhi_top_cover.stl"))

    print("Building touch PCB press-plate clamp...")
    clamp_part = build_touch_clamp()
    export_step(clamp_part, str(out_dir / "sesame_xiaozhi_touch_clamp.step"))
    export_stl(clamp_part, str(out_dir / "sesame_xiaozhi_touch_clamp.stl"))

    cover_assembled = cover_part.moved(Location((0, 0, DECK_Z)))
    assembly = Compound(children=[base_part, cover_assembled])
    export_step(assembly, str(out_dir / "sesame_xiaozhi_assembly.step"))

    print("Done! Exported v3 STEP and STL files to:", out_dir)
    print(f"  Base:        {TOTAL_W:.1f} x {BODY_L:.1f} x {BASE_TOTAL_H:.1f} mm (deck Z={DECK_Z:.1f})")
    print(f"  Top Cover:   {BODY_W:.1f} x {BODY_L:.1f} x {COVER_TOTAL_H:.1f} mm (+ ears ~{EAR_BASE_Z + EAR_HEIGHT:.1f} mm)")
    print(f"  Touch Clamp: 37.6 x 18.0 x 4.8 mm (2x M2 press-plate for 20x20 mm touch PCB)")
    print(f"  Assembly:    {TOTAL_W:.1f} x {BODY_L:.1f} x {DECK_Z + COVER_TOTAL_H:.1f} mm (ears ~{DECK_Z + EAR_BASE_Z + EAR_HEIGHT:.1f} mm)")
