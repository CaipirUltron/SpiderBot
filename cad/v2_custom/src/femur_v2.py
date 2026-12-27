from build123d import *

# === Parametric Dimensions (mm) — Femur v2 (Original Open-Waist Twin-U + Reinforced Ribs) ===
JOINT_PITCH = 55.0        # Center-to-center J2 <-> J3 distance
END_R = 6.0               # Rounded end radius (height Z = 12.0 mm)
TOTAL_LEN = JOINT_PITCH + 2 * END_R  # 67.0 mm
HEIGHT = 12.0             # Z height
WALL_T = 4.0              # Side wall thickness (front & back U-arms)
INNER_U_SPAN = 31.0       # Widened +1.50 mm from 29.50 mm (SG90 + MG90S clearance)
TOTAL_W = 2 * WALL_T + INNER_U_SPAN  # 39.0 mm

# Pivot holes (back wall, -X side)
PIVOT_HOLE_D = 6.0        # Ø 6.00 mm for integrated peg

# Horn cavities (front wall, +X side)
HUB_HOLE_D = 7.50         # Stock SG90 horn hub clearance
HORN_RECESS_DEPTH = 1.90  # Recessed from outer +X face (leaves 2.10 mm backing wall)
HORN_ARM_LEN = 18.0       # Hub center to rounded tip center
HORN_TIP_R = 2.00         # Tip width Ø 4.00 mm
HORN_HUB_R = 3.75         # Hub radius 3.75 mm (Ø 7.50 mm)
HORN_PIN_D = 1.60         # Pilot holes along horn slot for retention screws
HORN_PIN_OFFSETS = (9.5, 14.5)

# Iconic open-waist central truss (matches original femur_1.stl silhouette, reinforced!):
#   Bottom U bridge: Y = 23.0 .. 26.0 (3.0 mm thick, reinforced from 2.5 mm)
#   Open waist gap:  Y = 26.0 .. 32.0 (6.0 mm gap; outer sides COMPLETELY OPEN!)
#   Top U bridge:    Y = 32.0 .. 35.0 (3.0 mm thick, reinforced from 2.5 mm)
#   Two reinforced central ribs: 3.5 mm thick (reinforced from 2.5 mm) enclosing central oval slot
WAIST_Y1 = 26.0
WAIST_Y2 = 32.0
WAIST_CY = (WAIST_Y1 + WAIST_Y2) / 2.0  # 29.0
WEB_T = 3.0               # Reinforced transverse U-bars (was 2.5 mm)
BRIDGE_Y1 = WAIST_Y1 - WEB_T            # 23.0
BRIDGE_Y2 = WAIST_Y2 + WEB_T            # 35.0
RIB_T = 3.5               # Reinforced internal ribs (was 2.5 mm)
CENTER_SLOT_W = 10.0      # Central window width between the two reinforced ribs

Y1 = END_R
Y2 = TOTAL_LEN - END_R
ZC = HEIGHT / 2.0
CX = TOTAL_W / 2.0        # 19.5

def make_horn_cavity_cutter(y_hub, direction_y):
    y_tip = y_hub + direction_y * HORN_ARM_LEN
    with BuildPart() as cutter:
        with BuildSketch(Plane.YZ.offset(TOTAL_W - HORN_RECESS_DEPTH)):
            with Locations((y_hub, ZC)):
                Circle(HORN_HUB_R)
            with Locations((y_tip, ZC)):
                Circle(HORN_TIP_R)
            make_hull()
        extrude(amount=HORN_RECESS_DEPTH + 1.0)
    return cutter.part

with BuildPart() as bp:
    # 1. Build the 2D XY planform of the iconic open-waist twin-U femur and extrude along Z!
    #    - Bottom U-legs: Y = 0 .. WAIST_Y1 (rounded ends at Y=0..END_R added via stadium cuts or XZ rounds)
    #    - Top U-legs:    Y = WAIST_Y2 .. TOTAL_LEN
    #    - Two transverse U-bars at Y = BRIDGE_Y1..WAIST_Y1 and WAIST_Y2..BRIDGE_Y2
    #    - Central bridge block spanning X = CX - CENTER_SLOT_W/2 - RIB_T .. CX + CENTER_SLOT_W/2 + RIB_T
    #      across Y = WAIST_Y1 .. WAIST_Y2 (with central rounded window cut out)
    rib_outer_half_x = CENTER_SLOT_W / 2.0 + RIB_T  # 5.0 + 3.5 = 8.5 mm

    # Start with full-height extruded XY silhouette (Z = 0 .. HEIGHT)
    with BuildSketch(Plane.XY) as sk:
        # Bottom U: left leg, right leg, bottom transverse bar
        with Locations((WALL_T / 2.0, WAIST_Y1 / 2.0)):
            Rectangle(WALL_T, WAIST_Y1)
        with Locations((TOTAL_W - WALL_T / 2.0, WAIST_Y1 / 2.0)):
            Rectangle(WALL_T, WAIST_Y1)
        with Locations((CX, (BRIDGE_Y1 + WAIST_Y1) / 2.0)):
            Rectangle(TOTAL_W, WEB_T)

        # Top U: left leg, right leg, top transverse bar
        top_leg_len = TOTAL_LEN - WAIST_Y2
        with Locations((WALL_T / 2.0, WAIST_Y2 + top_leg_len / 2.0)):
            Rectangle(WALL_T, top_leg_len)
        with Locations((TOTAL_W - WALL_T / 2.0, WAIST_Y2 + top_leg_len / 2.0)):
            Rectangle(WALL_T, top_leg_len)
        with Locations((CX, (WAIST_Y2 + BRIDGE_Y2) / 2.0)):
            Rectangle(TOTAL_W, WEB_T)

        # Central twin-rib bridge connecting bottom U and top U across the open waist
        with Locations((CX, WAIST_CY)):
            Rectangle(2 * rib_outer_half_x, WAIST_Y2 - WAIST_Y1 + 2.0)

        # Subtract central rounded window between the two reinforced ribs
        with Locations((CX, WAIST_CY)):
            RectangleRounded(CENTER_SLOT_W, WAIST_Y2 - WAIST_Y1, radius=2.0, mode=Mode.SUBTRACT)

        # Fillet the 2D XY waist & U-corner vertices cleanly!
        # Inner U corners (at X=WALL_T & TOTAL_W-WALL_T, Y=BRIDGE_Y1 & BRIDGE_Y2)
        # and outer waist concave corners (at X=CX+-rib_outer_half_x, Y=WAIST_Y1 & WAIST_Y2)
        verts_to_fillet = [
            v for v in sk.vertices()
            if (
                # Inner U corners
                ((abs(v.X - WALL_T) < 0.1 or abs(v.X - (TOTAL_W - WALL_T)) < 0.1)
                 and (abs(v.Y - BRIDGE_Y1) < 0.1 or abs(v.Y - BRIDGE_Y2) < 0.1))
                or
                # Concave waist corners where open sides meet central ribs
                ((abs(v.X - (CX - rib_outer_half_x)) < 0.1 or abs(v.X - (CX + rib_outer_half_x)) < 0.1)
                 and (abs(v.Y - WAIST_Y1) < 0.1 or abs(v.Y - WAIST_Y2) < 0.1))
                or
                # Outer corners of the open waist (X=0 & TOTAL_W, Y=WAIST_Y1 & WAIST_Y2)
                ((abs(v.X) < 0.1 or abs(v.X - TOTAL_W) < 0.1)
                 and (abs(v.Y - WAIST_Y1) < 0.1 or abs(v.Y - WAIST_Y2) < 0.1))
            )
        ]
        if verts_to_fillet:
            fillet(verts_to_fillet, radius=2.2)

    extrude(amount=HEIGHT)

    # 2. Round the 4 end tips (Y = 0 and Y = TOTAL_LEN) to match stadium R = 6.0 mm profile in YZ!
    #    Intersect with a full-width stadium envelope in YZ (X = -1 .. TOTAL_W + 1)
    with BuildPart(mode=Mode.PRIVATE) as env:
        with BuildSketch(Plane.YZ.offset(-1.0)):
            with Locations((TOTAL_LEN / 2.0, ZC)):
                SlotOverall(TOTAL_LEN, HEIGHT)
        extrude(amount=TOTAL_W + 2.0)
    add(env.part, mode=Mode.INTERSECT)

    # 3. Back arm pivot holes (Ø 6.0 mm through back wall)
    for y_pos in (Y1, Y2):
        with Locations(Plane.YZ.offset(-0.5) * Pos(y_pos, ZC)):
            Cylinder(radius=PIVOT_HOLE_D / 2.0, height=WALL_T + 1.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

    # 4. Front arm hub through-holes (Ø 7.50 mm)
    for y_pos in (Y1, Y2):
        with Locations(Plane.YZ.offset(WALL_T + INNER_U_SPAN - 0.5) * Pos(y_pos, ZC)):
            Cylinder(radius=HUB_HOLE_D / 2.0, height=WALL_T + 1.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

    # 5. Tapered horn arm cavities (1.90 mm deep from outer +X face)
    add(make_horn_cavity_cutter(Y1, +1.0), mode=Mode.SUBTRACT)
    add(make_horn_cavity_cutter(Y2, -1.0), mode=Mode.SUBTRACT)

    # 6. Horn-retention screw pilot holes along both horn cavities
    for y_hub, dy in ((Y1, +1.0), (Y2, -1.0)):
        for off in HORN_PIN_OFFSETS:
            y_pin = y_hub + dy * off
            with Locations(Plane.YZ.offset(WALL_T + INNER_U_SPAN - 0.5) * Pos(y_pin, ZC)):
                Cylinder(radius=HORN_PIN_D / 2.0, height=WALL_T + 1.0,
                         align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

part = bp.part
