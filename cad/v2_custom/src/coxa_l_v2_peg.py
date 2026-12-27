from build123d import *

# === Parametric Dimensions (mm) — Coxa Left v2 (Integrated Peg + Structural Fillets) ===
FRONT_WALL_X0 = 11.77
FRONT_WALL_T = 4.50
FRONT_WALL_X1 = FRONT_WALL_X0 + FRONT_WALL_T  # 16.27

# J1 U-bracket (widened +1.40 mm from 27.10 -> 28.50 mm)
J1_ARM_T = 4.00
J1_INNER_SPAN = 28.50
TOTAL_H = 2 * J1_ARM_T + J1_INNER_SPAN  # 36.50 mm
J1_X = 10.27
J1_Y = 37.50
J1_ARM_R = 6.00
J1_ARM_X0 = J1_X - J1_ARM_R  # 4.27
J1_PIVOT_D = 6.00
J1_HUB_D = 7.50
HORN_RECESS_DEPTH = 1.90
HORN_ARM_LEN = 18.0
HORN_TIP_R = 2.00
HORN_HUB_R = 3.75
HORN_PIN_D = 1.60
HORN_PIN_OFFSETS = (9.5, 14.5)

# J2 servo mount frame
J2_FRAME_Y0 = 0.0
J2_FRAME_Y1 = 20.0
J2_CENTER_Y = 10.00
J2_POCKET_W_Y = 13.00
J2_POCKET_H_Z = 24.30      # +0.80 mm for wire clearance
J2_CENTER_Z = TOTAL_H / 2.0  # 18.25 mm
J2_SCREW_PITCH = 28.00
M2_PILOT_D = 1.85

# Integrated s_hold replacement (full-height spine + filleted cantilevered L-arm + pivot peg)
J2_SHAFT_Z = J2_CENTER_Z + 5.25  # 23.50 mm
BRIDGE_H_Z = 12.00
BRIDGE_INNER_X = -0.30     # 16.57 mm clear depth behind X=16.27 tab seat
BRIDGE_T_X = 2.00          # X = -2.30 .. -0.30
BRIDGE_OUTER_X = BRIDGE_INNER_X - BRIDGE_T_X  # -2.30
INNER_RAIL_T_Y = 3.50
PEG_D = 5.78
PEG_LEN = 4.20

def make_j1_arm(z_start):
    with BuildPart() as arm:
        with BuildSketch(Plane.XY.offset(z_start)):
            with Locations((J1_X, J1_Y)):
                Circle(J1_ARM_R)
            with Locations((J1_X, (16.5 + J1_Y) / 2.0)):
                Rectangle(2 * J1_ARM_R, J1_Y - 16.5)
        extrude(amount=J1_ARM_T)
    return arm.part

with BuildPart() as bp:
    # 1. J2 front servo mounting plate with rounded outer YZ corners (R = 2.0 mm)
    with BuildSketch(Plane.YZ.offset(FRONT_WALL_X0)):
        with Locations((J2_CENTER_Y, TOTAL_H / 2.0)):
            RectangleRounded(J2_FRAME_Y1 - J2_FRAME_Y0, TOTAL_H, radius=2.0)
    extrude(amount=FRONT_WALL_T)

    # 2. Bottom and top J1 U-bracket arms
    add(make_j1_arm(0.0))
    add(make_j1_arm(J1_ARM_T + J1_INNER_SPAN))

    # 3. Full-height vertical spine
    spine_x_len = FRONT_WALL_X0 - J1_ARM_X0 + 0.5
    spine_cx = (J1_ARM_X0 + FRONT_WALL_X0) / 2.0
    with Locations((spine_cx, J2_FRAME_Y1 - INNER_RAIL_T_Y / 2.0, TOTAL_H / 2.0)):
        Box(spine_x_len, INNER_RAIL_T_Y, TOTAL_H)

    # 4. Rear extension of the inner L-rail from spine (X=4.27) to back bridge (X=-0.30)
    ext_len = J1_ARM_X0 - BRIDGE_INNER_X + 1.0
    ext_cx = (J1_ARM_X0 + BRIDGE_INNER_X) / 2.0
    with Locations((ext_cx, J2_FRAME_Y1 - INNER_RAIL_T_Y / 2.0, J2_SHAFT_Z)):
        Box(ext_len, INNER_RAIL_T_Y, BRIDGE_H_Z)

    # 5. Integrated back bridge (cantilevered from L-rail, rounded around pivot axis Y=10.0)
    with BuildPart(mode=Mode.PRIVATE) as back_arm:
        with BuildSketch(Plane.YZ.offset(BRIDGE_OUTER_X)):
            with Locations((J2_CENTER_Y, J2_SHAFT_Z)):
                Circle(BRIDGE_H_Z / 2.0)
            with Locations(((J2_CENTER_Y + J2_FRAME_Y1) / 2.0, J2_SHAFT_Z)):
                Rectangle(J2_FRAME_Y1 - J2_CENTER_Y, BRIDGE_H_Z)
        extrude(amount=BRIDGE_T_X)
    add(back_arm.part)

    # --- STRUCTURAL & ERGONOMIC FILLETS ON THE L-BRACKET ---
    # a) Outer L-corner (vertical Z edge at X=-2.30, Y=20.00): R = 1.8 mm
    e_l_out = bp.edges().filter_by(Axis.Z).filter_by(
        lambda e: abs(e.center().X - BRIDGE_OUTER_X) < 0.2 and abs(e.center().Y - J2_FRAME_Y1) < 0.2
    )
    if e_l_out:
        fillet(e_l_out, radius=1.8)

    # b) Inner L-corner stress-relief fillet (vertical Z edge at X=-0.30, Y=16.50): R = 0.8 mm
    #    (clears MG90S/SG90 body safely while reinforcing the cantilever corner!)
    e_l_in = bp.edges().filter_by(Axis.Z).filter_by(
        lambda e: abs(e.center().X - BRIDGE_INNER_X) < 0.2 and abs(e.center().Y - (J2_FRAME_Y1 - INNER_RAIL_T_Y)) < 0.2
    )
    if e_l_in:
        fillet(e_l_in, radius=0.8)

    # c) Root fillets where L-rail meets vertical spine (Y-edges at X=4.27, Z=17.50 & 29.50): R = 1.5 mm
    e_root = bp.edges().filter_by(Axis.Y).filter_by(
        lambda e: abs(e.center().X - J1_ARM_X0) < 0.2 and (abs(e.center().Z - (J2_SHAFT_Z - BRIDGE_H_Z/2)) < 0.2 or abs(e.center().Z - (J2_SHAFT_Z + BRIDGE_H_Z/2)) < 0.2)
    )
    if e_root:
        fillet(e_root, radius=1.5)

    # d) Soften outer vertical edges of the spine (X=4.27, Y=16.50) & front plate outer edge (X=16.27, Y=0)
    e_spine_edges = bp.edges().filter_by(Axis.Z).filter_by(
        lambda e: (abs(e.center().X - J1_ARM_X0) < 0.2 and abs(e.center().Y - (J2_FRAME_Y1 - INNER_RAIL_T_Y)) < 0.2)
                  or (abs(e.center().X - FRONT_WALL_X1) < 0.2 and abs(e.center().Y - J2_FRAME_Y0) < 0.2)
                  or (abs(e.center().X - FRONT_WALL_X0) < 0.2 and abs(e.center().Y - J2_FRAME_Y0) < 0.2)
    )
    if e_spine_edges:
        fillet(e_spine_edges, radius=1.0)

    # 6. Integrated cylindrical pivot peg pointing in -X (X = -6.50 .. -2.30) + 0.5 mm tip chamfer
    with Locations(Plane.YZ.offset(BRIDGE_OUTER_X - PEG_LEN) * Pos(J2_CENTER_Y, J2_SHAFT_Z)):
        Cylinder(radius=PEG_D / 2.0, height=PEG_LEN + 0.5,
                 align=(Align.CENTER, Align.CENTER, Align.MIN))
    e_peg_tip = bp.edges().filter_by(GeomType.CIRCLE).filter_by(
        lambda e: abs(e.center().X - (BRIDGE_OUTER_X - PEG_LEN)) < 0.2
    )
    if e_peg_tip:
        chamfer(e_peg_tip, length=0.5)

    # --- SUBTRACTIONS ---
    # 7. Clean widened J2 rectangular servo pocket
    with Locations((FRONT_WALL_X0 + FRONT_WALL_T / 2.0, J2_CENTER_Y, J2_CENTER_Z)):
        Box(FRONT_WALL_T + 2.0, J2_POCKET_W_Y, J2_POCKET_H_Z, mode=Mode.SUBTRACT)

    # 8. J2 M2 mounting pilot holes
    for dz in (-J2_SCREW_PITCH / 2.0, +J2_SCREW_PITCH / 2.0):
        with Locations(Plane.YZ.offset(FRONT_WALL_X0 - 0.5) * Pos(J2_CENTER_Y, J2_CENTER_Z + dz)):
            Cylinder(radius=M2_PILOT_D / 2.0, height=FRONT_WALL_T + 1.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

    # 9. J1 bottom pivot hole
    with Locations((J1_X, J1_Y, -0.5)):
        Cylinder(radius=J1_PIVOT_D / 2.0, height=J1_ARM_T + 1.0,
                 align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

    # 10. J1 top hub hole
    with Locations((J1_X, J1_Y, TOTAL_H - J1_ARM_T - 0.5)):
        Cylinder(radius=J1_HUB_D / 2.0, height=J1_ARM_T + 1.0,
                 align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

    # 11. J1 top tapered horn cavity
    with BuildPart(mode=Mode.PRIVATE) as horn_cut:
        with BuildSketch(Plane.XY.offset(TOTAL_H - HORN_RECESS_DEPTH)):
            with Locations((J1_X, J1_Y)):
                Circle(HORN_HUB_R)
            with Locations((J1_X, J1_Y - HORN_ARM_LEN)):
                Circle(HORN_TIP_R)
            make_hull()
        extrude(amount=HORN_RECESS_DEPTH + 1.0)
    add(horn_cut.part, mode=Mode.SUBTRACT)

    # 12. Horn-retention screw pilot holes along J1 horn cavity
    for off in HORN_PIN_OFFSETS:
        with Locations((J1_X, J1_Y - off, TOTAL_H - J1_ARM_T - 0.5)):
            Cylinder(radius=HORN_PIN_D / 2.0, height=J1_ARM_T + 1.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

part = bp.part
