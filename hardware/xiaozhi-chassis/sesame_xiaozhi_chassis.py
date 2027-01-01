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
    fillet,
    loft,
)

# =============================================================================
# 1. PARAMETRIC DIMENSIONS (all in mm — tweak freely)
# =============================================================================

# --- Battery Bay (dead-center X=0, Y=0; fits 75x40x20 mm battery + wire/foam margin) ---
BAT_W = 41.0          # X inner width (40 mm + 1.0 mm clearance)
BAT_L = 76.0          # Y inner length (75 mm + 1.0 mm clearance)
BAT_D = 22.0          # Z inner depth (20 mm + 2.0 mm top headroom for leads/foam)
FLOOR_T = 2.0         # Bottom floor thickness

# --- 5x7 cm Perfboard Deck (starts directly above battery bay at Z=24.0 mm) ---
PERF_W = 50.0         # Nominal perfboard width (X)
PERF_L = 70.0         # Nominal perfboard length (Y)
PERF_CLEAR = 1.0      # Total clearance (+0.5 mm per side)
TRAY_W = PERF_W + PERF_CLEAR   # 51.0 mm inner width
TRAY_L = PERF_L + PERF_CLEAR   # 71.0 mm inner length
PERF_HOLE_DX = 46.0   # Measured 5x7cm perfboard corner hole X pitch (+-23.0 mm)
PERF_HOLE_DY = 65.5   # Measured 5x7cm perfboard corner hole Y pitch (+-32.75 mm)
M2_PILOT_R = 0.85     # M2 self-tapping pilot hole radius (Ø1.7 mm for PLA)

# --- Base Chassis (Lightweight Battery-Hugging Hull + 45-deg Waist Flare + Gusseted Wings) ---
BODY_W = 60.0         # Central body outer width (X: -30.0 .. +30.0)
BODY_L = 86.0         # Central body outer length (Y: -43.0 .. +43.0)
BODY_CORNER_R = 6.0   # Soft rounded corners (matches Sesame aesthetic)
UNDERBELLY_H = 7.0    # Reference lower skirt height
BELLY_BOT_W = 45.4    # Slim bottom width (2.2 mm wall around 41 mm battery bay)
BELLY_BOT_L = 80.4    # Slim bottom length (2.2 mm wall around 76 mm battery bay)
BELLY_MID_W = 46.4    # Drafted mid-hull width at FLARE_Z0 (2.7 mm wall)
BELLY_MID_L = 80.8    # Drafted mid-hull length at FLARE_Z0
FLARE_Z0 = 11.5       # Start of 45-deg support-free upper waist flare
FLARE_Z1 = 18.0       # End of flare (matches BODY_W x BODY_L = 60 x 86)
SERVO_WING_H = 17.0   # Reference deck height delta (DECK_Z = 24.0)
DECK_Z = UNDERBELLY_H + SERVO_WING_H  # 24.0 mm (flush seam with Cat Top Cover!)

COVER_WALL = 2.4      # Top cover wall thickness
COVER_CLEAR = 0.30    # Mating clearance per side on rabbet tenon
RABBET_H = 3.5        # Overlap height (base Z=24.0..27.5; cover local Z=0..3.5)
BASE_TOTAL_H = DECK_Z + RABBET_H      # 27.5 mm

TENON_W = BODY_W - 2.0 * (COVER_WALL + COVER_CLEAR)     # 54.6 mm
TENON_L = BODY_L - 2.0 * (COVER_WALL + COVER_CLEAR)     # 80.6 mm
TENON_R = max(0.5, BODY_CORNER_R - (COVER_WALL + COVER_CLEAR))  # 3.3 mm

# --- Side M2 Cover Fasteners (flat spotface seats across corner tangent) ---
COVER_SCREW_Y = 37.2          # +0.85 mm solid wall to perfboard tray (Y=35.5)
COVER_SCREW_Z_LOCAL = RABBET_H / 2.0  # 1.75 mm (world Z=25.75 mm)
COVER_SCREW_PILOT_DEPTH = 5.5 # Clears 41mm battery bay (X=+-20.5) by 1.3 mm; fits M2x6/M2x8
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
WING_L = 77.0         # Contoured wing length (Y=-38.5..+38.5, 4.7 mm around +-33.8 servo holes)
WING_Z_BOT = 14.5     # Underside of servo wings (Z=14.5..24.0 -> 8.0 mm M2 hole + 1.5 mm floor)
WING_H = DECK_Z - WING_Z_BOT  # 9.5 mm rigid servo wing height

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
LCD154_PCB_SHIFT_X = -1.8    # Shifts PCB left so active display sits centered at X=0 (matches photo)
LCD154_HOLE_DX = 38.1        # Measured mounting hole pitch along X
LCD154_HOLE_DY = 26.8        # Measured mounting hole pitch along tilted face
LCD154_STANDOFF_D = 2.4      # Boss height = 2.3 mm glass (3.3-1.0) + 0.1 mm anti-crush clearance
LCD154_CRADLE_D = 4.6        # Rail depth inward from inner front face
LCD154_BOSS_R = 2.1          # Ø4.2 mm M2 boss (1.25 mm wall, clears glass bezel edge cleanly)

# --- Separate Glue-On Cat Ears (original Sesame style; flat crown for upside-down print) ---
EAR_OFFSET_X = 15.0          # Symmetric center X on flat Z=40.0 crown shoulders
EAR_OFFSET_Y = 23.0          # Clears touch recess (Y=19.5) and front crown arc
EAR_PLUG_W = 11.0            # Ear bottom locating base width (X)
EAR_PLUG_D = 6.2             # Ear bottom locating base depth (Y)
EAR_PLUG_R = 2.1             # Base rounded corner radius
EAR_POCKET_DEPTH = 0.60      # Shallow alignment recess on flat Z=40.0 crown (Z=39.4..40.0)
EAR_POCKET_CLEAR = 0.15      # Glue clearance per side
EAR_HEIGHT = 14.0            # Ear height proud above Z=40.0 crown (total ear part height 14.6 mm)

# --- Right-Cheek Ø14 mm Round INMP441 Mic (omnidirectional, 13.0 mm side notch pitch) ---
MIC_SIDE_Y = 19.0            # Forward right cheek (clears hip servo arm, LCD & rear speaker)
MIC_SIDE_Z = 19.5            # High on cheek wall (local Z=12.5..26.5, world Z=40.5..54.5)
MIC_PCB_D = 14.0             # Round PCB outer diameter (from measured module photo)
MIC_SIDE_SLOPE = (56.9 / 2.0 - BODY_W / 2.0) / (REAR_ARC_START_Z - RABBET_H)  # -0.062
MIC_SIDE_TILT_RAD = math.atan(-MIC_SIDE_SLOPE)  # 3.548 deg inward wall taper
MIC_COS_TILT = math.cos(MIC_SIDE_TILT_RAD)
MIC_SIN_TILT = math.sin(MIC_SIDE_TILT_RAD)
MIC_SIDE_X_OUT = BODY_W / 2.0 + (MIC_SIDE_Z - RABBET_H) * MIC_SIDE_SLOPE  # 29.008 mm
RIGHT_MIC_PLANE = Plane(
    origin=(MIC_SIDE_X_OUT, MIC_SIDE_Y, MIC_SIDE_Z),
    x_dir=(0.0, 1.0, 0.0),
    z_dir=(MIC_COS_TILT, 0.0, MIC_SIN_TILT),
)
MIC_PORT_R = 1.5             # Ø3.0 mm acoustic through-hole
MIC_COUNTERSINK_R = 2.2      # Ø4.4 mm outer chamfer/countersink radius
MIC_COUNTERSINK_D = 0.55     # Countersink depth
MIC_SEAL_OR = 2.8            # Ø5.6 mm inner acoustic seal ring OD (seals golden PCB face)
MIC_SEAL_H = 0.6             # Seal ring & corner ledge height inward from inner cheek wall
MIC_SNAP_INNER_R = 7.15      # Ø14.30 mm snug snap circle inner radius (+0.15 mm/side)
MIC_CLIP_W = 3.2             # Tangential width of each diagonal snap arm
MIC_CLIP_T = 1.25            # Radial thickness of each springy snap arm
MIC_CLIP_PCB_GAP = 1.80      # Pocket depth for 1.6 mm PCB (+0.20 mm clearance)
MIC_CLIP_BEAD = 0.45         # Inward retention lip grabbing Ø14 mm PCB rim by 0.30 mm
MIC_CLIP_LIP_H = 1.00        # Lip thickness at clip tip
MIC_CLIP_ANGLES = (45.0, 135.0, 225.0, 315.0)  # Clears 0/180 notches & 2x3 pin headers!

# --- TTP223 Hidden Top-Center Touch (20x20 mm 4-hole pitch, ~24x24 mm PCB, 3-pin at -Y) ---
TTP_OFFSET_Y = 7.0           # Top-center petting zone (PCB center)
TTP_RECESS_W = 25.0          # Flat PCB seating recess width (fits ~24x24 mm board)
TTP_RECESS_L = 25.0          # Flat PCB seating recess length
TTP_HOLE_DX = 20.0           # 4x PCB locating hole X pitch (+-10.0 mm)
TTP_HOLE_DY = 20.0           # 4x PCB locating hole Y pitch (+-10.0 mm)
TTP_PIN_R = 0.9              # Ø1.8 mm locating pins (fit M2/M2.5/M3 holes)
TTP_PIN_H = 2.8              # Pin length downward from recess ceiling
TTP_REMAINING_WALL = 1.2     # Intact PLA sensing wall (no air gap, zero top hole!)
TTP_SOLDER_SLOT_W = 10.0     # Relief slot width for SIG/VCC/GND solder bumps on -Y edge
TTP_SOLDER_SLOT_L = 4.0      # Relief slot length
TTP_SOLDER_SLOT_D = 0.60     # Shallow depth into ceiling (leaves 0.60 mm intact roof!)
TTP_SOLDER_SLOT_DY = -8.8    # Offset toward -Y header edge (between rear mounting holes)
TTP_HDR_NOTCH_W = 12.0       # Clearance notch width on -Y recess rim for 3-pin header
TTP_CLAMP_BOSS_DX = 32.4     # Outer M2 clamp boss pitch (+-16.2 mm, clears 25mm pocket)
TTP_CLAMP_BOSS_R = 2.8       # Ø5.6 mm clamp boss outer radius
TTP_CLAMP_BOSS_H = 3.0       # Clamp boss height downward from inner roof (Z=34.4..37.4)
TTP_PAD_SHIFT_Y = 3.5        # Silver circular foil pad sits toward +Y opposite 3-pin header
TTP_RING_OR = 7.5            # Ø15.0 mm subtle outer engraved touch ring OD
TTP_RING_IR = 6.6            # Ø13.2 mm subtle outer engraved touch ring ID
TTP_RING_DEPTH = 0.30        # Shallow indicator groove depth on top exterior

# --- Rear Ø28.3 mm Round Speaker (3.9 mm outer rim, 4-point diagonal snap-fit clips) ---
SPK_OFFSET_Y = -21.5         # Rear half of flat crown (clears touch pocket & rear arc)
SPK_DIAMETER = 28.3          # Measured round speaker outer diameter
SPK_INNER_R = 14.30          # Snug Ø28.60 mm snap circle (+0.15 mm/side FDM clearance)
SPK_CLIP_W = 4.6             # Clip tangential width
SPK_CLIP_T = 1.45            # Slightly thinner arm for smooth PLA snap flex
SPK_CLIP_H = 5.35            # 4.15 mm rim pocket (3.9+0.25) + 1.2 mm bead (Z=32.05..37.4)
SPK_CLIP_BEAD = 0.50         # Inward lip to R=13.80 (grabs R=14.15 rim by 0.35 mm/side)
SPK_CLIP_ANGLES = (45.0, 135.0, 225.0, 315.0)  # Diagonal 4-point snap positions

# --- Rear Panel I/O (vertical rear wall local Z=0..28.5, Y=-43.0) ---
# Swapped layout (looking from rear): USB-C left (ESP32-S3) | PH2.0 center | KCD1 right
SWITCH_W = 12.1              # Measured KCD1 body 11.7 mm + 0.4 mm FDM clearance
SWITCH_H = 19.1              # Measured KCD1 body 18.5 mm + 0.6 mm barb-root clearance (21.4 mm barbs)
SWITCH_X = 11.4              # Right-rear placement (X=+5.35..+17.45)
SWITCH_Z_LOCAL = 13.5        # Spans local Z=3.95..23.05 (clears rabbet & top servo pins)

USBC_W = 12.5                # USB-C port access width
USBC_H = 8.0                 # USB-C port access height
USBC_X = -15.2               # Left-rear placement (aligned behind left-side ESP32-S3)
USBC_Z_LOCAL = 13.5          # World Z=37.5 mm (13.5 mm above perfboard deck Z=24.0)

# --- Rear PH2.0 Pull-Out Charging Slot + Internal Zip-Tie Anchor (Option B) ---
PH2_W = 8.8                  # Rounded pull-out slot width (fits 2-pin PH2.0 plug easily)
PH2_H = 6.6                  # Rounded pull-out slot height
PH2_R = 2.6                  # Smooth corner radius to prevent wire insulation wear
PH2_X = -2.0                 # Centered between USB-C (-8.95) and KCD1 (+4.80)
PH2_Z_LOCAL = 13.5           # Aligned horizontally with USB-C port
PH2_BEVEL_DEPTH = 0.6        # Gentle outer rim recess to soften exit edge
PH2_ANCHOR_Z_BOT = 20.5      # Zip-tie strain-relief bridge above PH2.0 slot (clears rabbet & arc)
PH2_ANCHOR_H = 3.0           # Bridge height (Z=20.5..23.5 mm)
PH2_ANCHOR_BAR_T = 2.0       # Crossbar thickness in Y
PH2_ANCHOR_GAP_Y = 2.2       # Zip-tie thread gap between rear wall and crossbar

# --- Right-Side Vertical L-Bracket for HW-170 16-Ch PCA9685 (62.5 x 25.4 mm, holes 55.5 x 19.0 mm) ---
PERF_BOARD_T = 1.6           # Nominal 5x7 cm perfboard thickness (mount Z=0 sits at cover local Z=1.6)
PCA_PLATE_X_IN = 20.6        # -X face of vertical plate (plate X=[20.6, 22.6], clears mic snap X>=23.2)
PCA_PLATE_T = 2.0            # Vertical back plate thickness
PCA_BOSS_PROTRUDE = 0.6      # 4x M2.5 bosses protrude -X to X=20.0 (PCB sits X=[18.4, 20.0])
PCA_OFFSET_Y = 0.0           # PCB Y=[-31.25, +31.25] (clears front LCD cradle, rear wall & rear M2 screw)
PCA_Z_BOT = 1.6              # Mount local Z of PCB bottom edge -> cover local Z=3.2..28.6 mm
PCA_PCB_W = 25.4             # HW-170 PCB width (becomes vertical height Z)
PCA_PCB_L = 62.5             # HW-170 PCB length (along Y)
PCA_HOLE_DY = 55.5           # Verified from quadruped-desk-pet base STL
PCA_HOLE_DZ = 19.0           # Verified from quadruped-desk-pet base STL
PCA_PILOT_R = 1.10           # Ø2.2 mm self-tapping pilot hole for M2.5x6/8 (or M3x6)
PCA_FOOT_T = 2.8             # Bottom mounting rail thickness on perfboard (shares right (+23.0,+-32.75) M2 holes)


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


def build_cat_ear_part(side=1.0):
    """
    Build one separate glue-on cat ear styled after original Sesame Top-Cover-Cat-v100.
    Local frame: flat Z=0.0 bottom locating base centered at (0, 0), +Y=front, +Z=up.
    Prints cleanly upright (Z=0 on bed) with zero supports; mirrors across YZ for left ear.
    """
    p_z = EAR_POCKET_DEPTH  # 0.60 mm locating plug height
    front_slope = -0.1800   # exact collinear 10.2 deg backward lean matching tilted head face
    tilt_rad = math.atan(-front_slope)
    cos_e = math.cos(tilt_rad)
    sin_e = math.sin(tilt_rad)

    def ear_sk(z, x0, x1, y0, y1, r):
        w = x1 - x0
        d = y1 - y0
        cx = 0.5 * (x0 + x1)
        cy = 0.5 * (y0 + y1)
        rr = safe_r(w, d, r)
        with BuildSketch(Plane.XY.offset(z)) as sk:
            with Locations((cx, cy)):
                RectangleRounded(w, d, rr)
        return sk.sketch

    with BuildPart() as ear:
        # Flat 0.60 mm bottom locating plug (drops into cover's matching alignment pocket)
        with BuildSketch(Plane.XY.offset(0.0)):
            RectangleRounded(EAR_PLUG_W, EAR_PLUG_D, EAR_PLUG_R)
        extrude(amount=p_z)

        # Wide-flared Sesame wedge body (Z=0.60 .. 14.80 mm, +14.2 mm proud above crown)
        # Collinear front face y_max = 3.10 + front_slope * (z - p_z)
        sections = [
            (p_z,        -5.5, 5.5, -3.10, 3.10, 2.10),
            (p_z + 4.0,  -2.4, 7.6, -2.90, 3.10 + front_slope * 4.0,  2.00),
            (p_z + 8.6,   1.4, 8.8, -2.68, 3.10 + front_slope * 8.6,  1.80),
            (p_z + 12.2,  4.4, 8.4, -2.52, 3.10 + front_slope * 12.2, 1.30),
            (p_z + 13.8,  5.3, 7.5, -2.42, 3.10 + front_slope * 13.8, 0.95),
            (p_z + 14.4,  5.7, 7.0, -2.15, 3.10 + front_slope * 14.2, 0.60),
        ]
        loft([ear_sk(*s) for s in sections], ruled=True)

        # Exact tilted front plane: x_dir=(+1,0,0), z_dir=(0,cos,sin)
        # Note right-hand rule: y_dir = z x x = (0, +sin, -cos) points DOWN, so use -v to go UP!
        ear_front = Plane(
            origin=(0.0, 3.10, p_z),
            x_dir=(1.0, 0.0, 0.0),
            z_dir=(0.0, cos_e, sin_e),
        )

        # Step 1: soft outer bevel step of rounded-triangle inner-ear dish (0.75 mm deep)
        with BuildSketch(ear_front.offset(0.2)) as sk_outer:
            Polygon((-2.6, -1.5), (4.8, -1.5), (6.0, -10.2), align=None)
            fillet(sk_outer.vertices(), radius=1.10)
        extrude(amount=-0.95, mode=Mode.SUBTRACT)

        # Step 2: deeper sculpted concave inner-ear dish (2.25 mm total depth, solid back >1.9 mm)
        with BuildSketch(ear_front.offset(0.2)) as sk_inner:
            Polygon((-1.2, -2.2), (4.0, -2.2), (5.1, -8.8), align=None)
            fillet(sk_inner.vertices(), radius=0.95)
        extrude(amount=-2.45, mode=Mode.SUBTRACT)

    part = ear.part
    if side < 0:
        part = part.mirror(Plane.YZ)
    return part


# =============================================================================
# 3. BUILD BASE CHASSIS (Tapered Underbelly + Rounded Servo Wings + Rabbet)
# =============================================================================

def build_base_chassis():
    with BuildPart() as base:
        # 3.1 Slim battery-hugging lower hull (Z=0..FLARE_Z0=11.5 mm)
        with BuildSketch(Plane.XY):
            RectangleRounded(BELLY_BOT_W, BELLY_BOT_L, 4.5)
        with BuildSketch(Plane.XY.offset(FLARE_Z0)):
            RectangleRounded(BELLY_MID_W, BELLY_MID_L, 5.0)
        loft(ruled=True)

        # 3.2 45-deg support-free upper waist flare (Z=11.5..18.0 mm -> 60 x 86 mm)
        with BuildSketch(Plane.XY.offset(FLARE_Z0)):
            RectangleRounded(BELLY_MID_W, BELLY_MID_L, 5.0)
        with BuildSketch(Plane.XY.offset(FLARE_Z1)):
            RectangleRounded(BODY_W, BODY_L, BODY_CORNER_R)
        loft(ruled=True)

        # 3.3 Upper waist band (60 x 86 mm, Z=18.0..24.0 mm)
        with BuildSketch(Plane.XY.offset(FLARE_Z1)):
            RectangleRounded(BODY_W, BODY_L, BODY_CORNER_R)
        extrude(amount=DECK_Z - FLARE_Z1)

        # 3.4 Lightweighted contoured MG90S servo wings (95.0 x 77.0 x 9.5 mm at Z=14.5..24.0 mm)
        with BuildSketch(Plane.XY.offset(WING_Z_BOT)):
            RectangleRounded(TOTAL_W, WING_L, WING_CORNER_R)
        extrude(amount=WING_H)

        # 3.4b 6x 45-deg self-supporting underside stiffening gussets under servo wings
        for sx in (-1.0, 1.0):
            for gy in (-34.0, 0.0, 34.0):
                with BuildSketch(Plane.XZ.offset(-gy)):
                    Polygon(
                        (sx * 23.0, 3.0),
                        (sx * 34.5, WING_Z_BOT + 0.2),
                        (sx * 23.0, WING_Z_BOT + 0.2),
                        align=None,
                    )
                extrude(amount=1.8, both=True)

        # 3.5 Upper rabbet tenon (54.6 x 80.6 x 3.5 mm at Z=24.0..27.5 mm)
        with BuildSketch(Plane.XY.offset(DECK_Z)):
            RectangleRounded(TENON_W, TENON_L, TENON_R)
        extrude(amount=RABBET_H)

        # 3.6 Centered battery compartment (41.0 x 76.0 mm, floor=2.0 mm)
        with Locations((0, 0, FLOOR_T)):
            Box(
                BAT_W,
                BAT_L,
                BAT_D + RABBET_H + 2.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # 3.6b 3x battery-floor rounded weight-relief & cooling cutouts (leaves 4.5 mm rim + 5.5 mm ribs)
        with BuildSketch(Plane.XY.offset(-0.5)):
            for fy in (-23.0, 0.0, 23.0):
                with Locations((0.0, fy)):
                    RectangleRounded(31.0, 17.5, 4.5)
        extrude(amount=FLOOR_T + 1.0, mode=Mode.SUBTRACT)

        # 3.7 Upper 5x7 cm perfboard deck (51.0 x 71.0 mm, starts at Z=24.0 mm)
        with Locations((0, 0, DECK_Z)):
            Box(
                TRAY_W,
                TRAY_L,
                RABBET_H + 2.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # 3.7b 4x hidden top-down truss pockets under perfboard side shelves (|X|=22.4..25.4, Z=17.5..24.0)
        with BuildSketch(Plane.XY.offset(17.5)):
            for sx in (-1.0, 1.0):
                for sy in (-17.5, 17.5):
                    with Locations((sx * 23.9, sy)):
                        RectangleRounded(3.0, 20.0, 1.1)
        extrude(amount=DECK_Z - 17.5 + 0.5, mode=Mode.SUBTRACT)

        # 3.7c 4x wing-shoulder I-beam lightening cutouts (through Z=14.5..24.0)
        with BuildSketch(Plane.XY.offset(WING_Z_BOT - 1.0)):
            for sx in (-1.0, 1.0):
                for sy in (-20.0, 20.0):
                    with Locations((sx * 32.7, sy)):
                        RectangleRounded(3.0, 17.0, 1.2)
        extrude(amount=WING_H + 2.0, mode=Mode.SUBTRACT)

        # 3.8 Rear perfboard-edge battery-lead channel (18.0 x 4.5 mm -> 3.25 mm open behind perfboard)
        with Locations((0, -36.5, DECK_Z - 3.0)):
            Box(
                18.0,
                4.5,
                RABBET_H + 5.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # 3.9 4x MG90S hip servo pockets (open on outer edge, inner wall at |X|=35.5)
        pocket_w = SERVO_W + 0.6
        pocket_x_center = BODY_W / 2.0 + SERVO_STANDOFF + pocket_w / 2.0  # 41.8 mm
        with Locations(
            (pocket_x_center, SERVO_Y_OFFSET, WING_Z_BOT - 1.0),
            (pocket_x_center, -SERVO_Y_OFFSET, WING_Z_BOT - 1.0),
            (-pocket_x_center, SERVO_Y_OFFSET, WING_Z_BOT - 1.0),
            (-pocket_x_center, -SERVO_Y_OFFSET, WING_Z_BOT - 1.0),
        ):
            Box(
                pocket_w,
                SERVO_L,
                WING_H + 2.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # 3.10 2x side servo-wire routing slots in wings (13.0 x 6.0 mm, fits 4x Dupont plugs)
        wing_slot_x = BODY_W / 2.0 + SERVO_STANDOFF + 6.5  # Inner face at |X|=35.5
        with Locations(
            (wing_slot_x, 0, WING_Z_BOT - 1.0),
            (-wing_slot_x, 0, WING_Z_BOT - 1.0),
        ):
            Box(
                13.0,
                6.0,
                WING_H + 2.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # 3.11 2x upper side servo-cable entry notches across base rabbet into perfboard tray
        for sx in (-26.5, 26.5):
            with Locations((sx, 0, DECK_Z)):
                Box(
                    4.0,
                    10.0,
                    RABBET_H + 1.5,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                    mode=Mode.SUBTRACT,
                )

        # 3.12 8x M2 self-tapping pilot holes for 4x MG90S servos (8.0 mm deep, 1.5 mm floor above Z=14.5)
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
                height=8.0,
                align=(Align.CENTER, Align.CENTER, Align.MAX),
                mode=Mode.SUBTRACT,
            )

        # 3.13 4x M2 mounting holes on the perfboard support shelf (46.0 x 65.5 mm pitch -> +-23.0, +-32.75)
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

        # 3.14 4x side M2 pilot holes in solid corner bosses of rabbet tenon
        cover_screw_z = DECK_Z + COVER_SCREW_Z_LOCAL  # 25.75 mm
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
        # 4.1 CUT FLAT GLUE-ALIGNMENT POCKETS FOR SEPARATE CAT EARS (flat Z=40.0 roof!)
        # ---------------------------------------------------------------------
        for side in (-1.0, 1.0):
            with BuildSketch(Plane.XY.offset(COVER_TOTAL_H - EAR_POCKET_DEPTH)):
                with Locations((side * EAR_OFFSET_X, EAR_OFFSET_Y)):
                    RectangleRounded(
                        EAR_PLUG_W + 2.0 * EAR_POCKET_CLEAR,
                        EAR_PLUG_D + 2.0 * EAR_POCKET_CLEAR,
                        EAR_PLUG_R + EAR_POCKET_CLEAR,
                    )
            extrude(amount=EAR_POCKET_DEPTH + 0.5, mode=Mode.SUBTRACT)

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
        extrude(amount=-(2.6 + 0.5))

        # 4x M2 standoff bosses (height 2.4 mm inward from inner front wall)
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
        # 4.3 ADD INTERNAL MOUNTS (Right-Cheek Ø14 Mic, 20x20 Touch, Ø28 Speaker)
        # ---------------------------------------------------------------------
        # Right-cheek Ø14 mm INMP441 tool-free 4-point snap-fit cradle (embedded 0.5 mm into wall)
        in_mic = RIGHT_MIC_PLANE.offset(-COVER_WALL + 0.5)
        mic_arm_r = MIC_SNAP_INNER_R + MIC_CLIP_T / 2.0
        mic_ledge_r = 7.30  # spans R=6.20..8.40 flush with 0.6 mm seal ring
        mic_bead_r = MIC_SNAP_INNER_R - MIC_CLIP_BEAD / 2.0 + 0.05
        mic_total_h = MIC_SEAL_H + MIC_CLIP_PCB_GAP + MIC_CLIP_LIP_H  # 3.40 mm inward

        # Center acoustic seal ring + 4 diagonal corner seating ledges (0.6 mm proud)
        with BuildSketch(in_mic):
            Circle(MIC_SEAL_OR)
            for deg in MIC_CLIP_ANGLES:
                rad = math.radians(deg)
                ux, uy = math.cos(rad), math.sin(rad)
                with Locations(Location((ux * mic_ledge_r, uy * mic_ledge_r), (0, 0, deg))):
                    RectangleRounded(2.20, MIC_CLIP_W, 0.20)
        extrude(amount=-(MIC_SEAL_H + 0.5))

        # 4x diagonal springy clip arms (inner face at R=7.15 mm -> Ø14.30 mm)
        with BuildSketch(in_mic):
            for deg in MIC_CLIP_ANGLES:
                rad = math.radians(deg)
                ux, uy = math.cos(rad), math.sin(rad)
                with Locations(Location((ux * mic_arm_r, uy * mic_arm_r), (0, 0, deg))):
                    RectangleRounded(MIC_CLIP_T, MIC_CLIP_W, 0.20)
        extrude(amount=-(mic_total_h + 0.5))

        # 4x inward retention beads at clip tips (grab Ø14 mm PCB rim by 0.30 mm)
        with BuildSketch(in_mic.offset(-(MIC_SEAL_H + MIC_CLIP_PCB_GAP + 0.5))):
            for deg in MIC_CLIP_ANGLES:
                rad = math.radians(deg)
                ux, uy = math.cos(rad), math.sin(rad)
                with Locations(Location((ux * mic_bead_r, uy * mic_bead_r), (0, 0, deg))):
                    RectangleRounded(MIC_CLIP_BEAD + 0.10, MIC_CLIP_W, 0.15)
        extrude(amount=-MIC_CLIP_LIP_H)

        # Touch module: 2x outer M2 clamp bosses (for separate press-plate clamp)
        for tx in (-TTP_CLAMP_BOSS_DX / 2.0, TTP_CLAMP_BOSS_DX / 2.0):
            with Locations((tx, TTP_OFFSET_Y, INNER_H - TTP_CLAMP_BOSS_H)):
                Cylinder(
                    radius=TTP_CLAMP_BOSS_R,
                    height=TTP_CLAMP_BOSS_H + 0.5,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )

        # Rear Ø28.3 mm Round Speaker: 4x diagonal elastic snap-fit clips (45/135/225/315 deg)
        for deg in SPK_CLIP_ANGLES:
            rad = math.radians(deg)
            ux, uy = math.cos(rad), math.sin(rad)
            # Main clip arm (inner face at R = SPK_INNER_R = 14.30 mm)
            arm_r = SPK_INNER_R + SPK_CLIP_T / 2.0
            with Locations((ux * arm_r, SPK_OFFSET_Y + uy * arm_r, INNER_H - SPK_CLIP_H)):
                Box(
                    SPK_CLIP_T,
                    SPK_CLIP_W,
                    SPK_CLIP_H + 0.5,
                    rotation=(0, 0, deg),
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )
            # Gentle inward retention bead at bottom tip (0.50 mm lip, 1.2 mm tall)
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
        # Right-cheek mic center acoustic port (Ø3.0 mm) + outer chamfer (Ø4.4 x 0.55 mm)
        with BuildSketch(RIGHT_MIC_PLANE.offset(0.6)):
            Circle(MIC_PORT_R)
        extrude(amount=-(COVER_WALL + MIC_SEAL_H + 1.8), mode=Mode.SUBTRACT)
        with BuildSketch(RIGHT_MIC_PLANE.offset(0.6)):
            Circle(MIC_COUNTERSINK_R)
        extrude(amount=-(MIC_COUNTERSINK_D + 0.6), mode=Mode.SUBTRACT)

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
        # Shallow solder-bump relief slot on -Y header edge (leaves 0.60 mm intact top roof!)
        with Locations((0, TTP_OFFSET_Y + TTP_SOLDER_SLOT_DY, ttp_ceiling - 0.1)):
            Box(
                TTP_SOLDER_SLOT_W,
                TTP_SOLDER_SLOT_L,
                TTP_SOLDER_SLOT_D + 0.1,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )
        # Clearance notch on -Y recess rim so bent 3-pin header clears effortlessly
        with Locations((0, TTP_OFFSET_Y - TTP_RECESS_L / 2.0 - 0.8, INNER_H - 0.5)):
            Box(
                TTP_HDR_NOTCH_W,
                2.6,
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
        # Subtle engraved top touch ring (0.30 mm deep, shifted +Y directly over silver foil pad)
        with BuildSketch(Plane.XY.offset(COVER_TOTAL_H - TTP_RING_DEPTH)):
            with Locations((0, TTP_OFFSET_Y + TTP_PAD_SHIFT_Y)):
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
    and uses two 3.4 mm riser ribs at X=+-11.4 mm to press a 1.0 mm touch PCB dead-flat
    against the 1.2 mm intact roof ceiling (Z=38.8 mm) while leaving the center open.
    """
    clamp_w = 37.6
    clamp_l = 18.0
    plate_t = 2.0
    riser_h = 3.4  # bridges Z=34.4 boss face -> Z=37.8 underside of 1.0 mm PCB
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


def build_pca9685_mount():
    """
    Right-side vertical L-bracket for the HW-170 16-channel PCA9685 (62.5 x 25.4 mm,
    mounting hole pitch 55.5 x 19.0 mm verified from quadruped-desk-pet base STL).
    Prints 100% support-free upright (Z=0 flat on bed).
    Local Z=0.0 sits on top of the 1.6 mm 5x7 cm perfboard (world Z=DECK_Z+1.6=25.6 mm).
    Shares the two right perfboard corner M2 holes (+22.0, +-32.0); stock 3P servo pins,
    green terminal, and 1000uF cap remain untouched facing -X (remove 6P bent I2C header).
    """
    # Right-handed plane: x_dir=(0,+1,0) [+Y], z_dir=(+1,0,0) [+X] -> y_dir = z x x = (0,0,+1) [+Z]
    yz_plane = Plane(
        origin=(PCA_PLATE_X_IN, 0.0, 0.0),
        x_dir=(0.0, 1.0, 0.0),
        z_dir=(1.0, 0.0, 0.0),
    )

    with BuildPart() as mount:
        # 1. Bottom perfboard mounting rail (Z=0..2.8, X=20.0..25.3, Y=-35.0..+35.0)
        with BuildSketch(Plane.XY.offset(0.0)):
            with Locations((22.65, 0.0)):
                RectangleRounded(5.3, 70.0, 2.2)
        extrude(amount=PCA_FOOT_T)

        # 2. Lower PCB resting shelf protruding -X to X=17.8 (Z=0..1.55)
        with BuildSketch(Plane.XY.offset(0.0)):
            with Locations((19.4, PCA_OFFSET_Y)):
                RectangleRounded(3.2, 60.0, 0.8)
        extrude(amount=PCA_Z_BOT - 0.05)

        # 3. Vertical back plate (X=20.6..22.6, Y=-29.9..+29.5, Z=0..27.0; clears rear M2 & front cover curve)
        with BuildSketch(Plane.XY.offset(0.0)):
            with Locations((PCA_PLATE_X_IN + PCA_PLATE_T / 2.0, -0.2)):
                RectangleRounded(PCA_PLATE_T, 59.4, 0.6)
        extrude(amount=PCA_Z_BOT + PCA_PCB_W)

        # 3b. Thickened solid rear pillar & front-bottom boss block (+1.2 mm +X -> 3.8 mm M2.5 depth)
        with BuildSketch(Plane.XY.offset(0.0)):
            with Locations((22.2, -26.2)):
                RectangleRounded(3.2, 7.4, 0.6)
        extrude(amount=PCA_Z_BOT + PCA_PCB_W)
        with BuildSketch(Plane.XY.offset(0.0)):
            with Locations((22.2, 25.5)):
                RectangleRounded(3.2, 8.0, 0.6)
        extrude(amount=9.0)

        # 4. Continuous +X L-corner triangular spine + two solid-pillar gussets (no middle gusset in cutout)
        #    Note: Plane.XZ normal is -Y, so offset(+0.75) sits at world Y=-0.75 -> spans Y=[-29.0, +27.5]
        with BuildSketch(Plane.XZ.offset(0.75)):
            Polygon((22.4, 2.6), (25.2, 2.6), (22.4, 6.2), align=None)
        extrude(amount=28.25, both=True)
        # Rear full-height gusset on solid rear pillar (Y=[-26.6, -23.4])
        with BuildSketch(Plane.XZ.offset(25.0)):
            Polygon((22.4, 2.6), (25.2, 2.6), (22.4, 24.0), align=None)
        extrude(amount=1.6, both=True)
        # Front-low gusset on solid front pillar (Y=[+21.9, +25.1], clears right-cheek mic Z_cover>=11.1)
        with BuildSketch(Plane.XZ.offset(-23.5)):
            Polygon((22.4, 2.6), (25.2, 2.6), (22.4, 9.0), align=None)
        extrude(amount=1.6, both=True)

        # 5. 4x M2.5 mounting bosses protruding -X by 0.8 mm (R=2.2 clears rear M2 head R=2.05 at Y=-32.0)
        for hy in (PCA_OFFSET_Y - PCA_HOLE_DY / 2.0, PCA_OFFSET_Y + PCA_HOLE_DY / 2.0):
            for hz in (PCA_Z_BOT + 3.2, PCA_Z_BOT + 3.2 + PCA_HOLE_DZ):
                with BuildSketch(yz_plane.offset(0.2)):
                    with Locations((hy, hz)):
                        Circle(2.2)
                extrude(amount=-(PCA_BOSS_PROTRUDE + 0.2))

        # 6. Chamfered octagonal central cutout strictly within X=[20.1, 22.7], Y=[-22.0, +21.0], Z=[6.5, 22.0]
        with BuildSketch(yz_plane.offset(-0.5)):
            Polygon(
                (-22.0,  6.5),
                ( 21.0,  6.5),
                ( 21.0, 17.5),
                ( 16.5, 22.0),
                (-17.5, 22.0),
                (-22.0, 17.5),
                align=None,
            )
        extrude(amount=PCA_PLATE_T + 0.6, mode=Mode.SUBTRACT)

        # 7. 4x M2.5 pilot holes (Ø2.2 mm) through bosses + vertical plate / thickened pillars (X=19.5..24.1)
        with BuildSketch(yz_plane.offset(-PCA_BOSS_PROTRUDE - 0.5)):
            for hy in (PCA_OFFSET_Y - PCA_HOLE_DY / 2.0, PCA_OFFSET_Y + PCA_HOLE_DY / 2.0):
                for hz in (PCA_Z_BOT + 3.2, PCA_Z_BOT + 3.2 + PCA_HOLE_DZ):
                    with Locations((hy, hz)):
                        Circle(PCA_PILOT_R)
        extrude(amount=4.6, mode=Mode.SUBTRACT)

        # 8. 2x M2 clearance holes (Ø2.4 mm) at perfboard right corners (+23.0, +-32.75)
        with BuildSketch(Plane.XY.offset(-0.5)):
            for sy in (-PERF_HOLE_DY / 2.0, PERF_HOLE_DY / 2.0):
                with Locations((PERF_HOLE_DX / 2.0, sy)):
                    Circle(1.2)
        extrude(amount=PCA_FOOT_T + 1.0, mode=Mode.SUBTRACT)

    return mount.part


# =============================================================================
# 5. EXPORT STEP + STL
# =============================================================================

if __name__ == "__main__":
    out_dir = Path(__file__).resolve().parent / "out"
    out_dir.mkdir(parents=True, exist_ok=True)

    print("Building v5 Sesame-Cat tapered base chassis...")
    base_part = build_base_chassis()
    export_step(base_part, str(out_dir / "sesame_xiaozhi_base.step"))
    export_stl(base_part, str(out_dir / "sesame_xiaozhi_base.stl"))

    print("Building v5 flat-top Sesame-Cat top cover (swapped rear USB-C/KCD1, side-cheek Ø14 mic)...")
    cover_part = build_top_cover()
    export_step(cover_part, str(out_dir / "sesame_xiaozhi_top_cover.step"))
    export_stl(cover_part, str(out_dir / "sesame_xiaozhi_top_cover.stl"))

    print("Building separate sculpted Sesame-style cat ears (L & R, flat base Z=0)...")
    ear_r = build_cat_ear_part(side=1.0)
    ear_l = build_cat_ear_part(side=-1.0)
    export_step(ear_r, str(out_dir / "sesame_xiaozhi_cat_ear_R.step"))
    export_stl(ear_r, str(out_dir / "sesame_xiaozhi_cat_ear_R.stl"))
    export_step(ear_l, str(out_dir / "sesame_xiaozhi_cat_ear_L.step"))
    export_stl(ear_l, str(out_dir / "sesame_xiaozhi_cat_ear_L.stl"))

    print("Building touch PCB press-plate clamp...")
    clamp_part = build_touch_clamp()
    export_step(clamp_part, str(out_dir / "sesame_xiaozhi_touch_clamp.step"))
    export_stl(clamp_part, str(out_dir / "sesame_xiaozhi_touch_clamp.stl"))

    print("Building PCA9685 right-side vertical L-bracket mount...")
    pca_mount_part = build_pca9685_mount()
    export_step(pca_mount_part, str(out_dir / "sesame_xiaozhi_pca9685_mount.step"))
    export_stl(pca_mount_part, str(out_dir / "sesame_xiaozhi_pca9685_mount.stl"))

    cover_assembled = cover_part.moved(Location((0, 0, DECK_Z)))
    ear_z_world = DECK_Z + COVER_TOTAL_H - EAR_POCKET_DEPTH
    ear_r_asm = ear_r.moved(Location((EAR_OFFSET_X, EAR_OFFSET_Y, ear_z_world)))
    ear_l_asm = ear_l.moved(Location((-EAR_OFFSET_X, EAR_OFFSET_Y, ear_z_world)))
    pca_mount_asm = pca_mount_part.moved(Location((0, 0, DECK_Z + PERF_BOARD_T)))
    assembly = Compound(children=[base_part, cover_assembled, ear_r_asm, ear_l_asm, pca_mount_asm])
    export_step(assembly, str(out_dir / "sesame_xiaozhi_assembly.step"))

    print("Done! Exported v5 STEP and STL files to:", out_dir)
    print(f"  Base:          {TOTAL_W:.1f} x {BODY_L:.1f} x {BASE_TOTAL_H:.1f} mm (deck Z={DECK_Z:.1f})")
    print(f"  Top Cover:     {BODY_W:.1f} x {BODY_L:.1f} x {COVER_TOTAL_H:.1f} mm (flat Z={COVER_TOTAL_H:.1f} upside-down print!)")
    print(f"  Cat Ears:      L & R separate sculpted parts ({EAR_PLUG_W:.1f}x{EAR_PLUG_D:.1f} plug, +{EAR_HEIGHT:.1f} mm tall)")
    print(f"  Touch Clamp:   37.6 x 18.0 x 5.4 mm (2x M2 press-plate for 1.0 mm touch PCB)")
    print(f"  PCA9685 Mount: X={PCA_PLATE_X_IN:.1f}..{PCA_PLATE_X_IN + PCA_PLATE_T:.1f}, Z={DECK_Z + PERF_BOARD_T:.1f}..{DECK_Z + PERF_BOARD_T + PCA_Z_BOT + PCA_PCB_W:.1f} mm (holes {PCA_HOLE_DY:.1f}x{PCA_HOLE_DZ:.1f} mm)")
    print(f"  Assembly:      {TOTAL_W:.1f} x {BODY_L:.1f} x {DECK_Z + COVER_TOTAL_H + EAR_HEIGHT:.1f} mm")
