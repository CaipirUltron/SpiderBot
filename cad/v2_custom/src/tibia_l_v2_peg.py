from build123d import *

# === Parametric Dimensions (mm) — Tibia Left v2 (Integrated Peg + Rounded Fin Tip) ===
FRONT_WALL_X0 = 11.77
FRONT_WALL_T = 4.50
FRONT_WALL_X1 = FRONT_WALL_X0 + FRONT_WALL_T  # 16.27

# J3 servo pocket & M2 mounting holes
J3_CENTER_Y = 10.00
J3_CENTER_Z = 74.75
J3_POCKET_W_Y = 13.00
J3_POCKET_H_Z = 24.30      # +0.80 mm for wire clearance
J3_SCREW_PITCH = 28.00
M2_PILOT_D = 1.85

# Integrated s_hold replacement (left rail Y=0..3.5 + filleted cantilevered L-arm + pivot peg)
J3_SHAFT_Z = J3_CENTER_Z + 5.25  # 80.00 mm
BRIDGE_H_Z = 12.00         # Z = 74.00 .. 86.00
BRIDGE_INNER_X = -0.30     # 16.57 mm clear depth behind X=16.27 tab seat
BRIDGE_T_X = 2.00          # X = -2.30 .. -0.30
BRIDGE_OUTER_X = BRIDGE_INNER_X - BRIDGE_T_X  # -2.30
RAIL_T_Y = 3.50
PEG_D = 5.78
PEG_LEN = 4.20

with BuildPart() as bp:
    # 1. Iconic spider-leg main blade in YZ plane, with rounded knee fin tip (R ~ 1.6 mm)
    with BuildSketch(Plane.YZ.offset(FRONT_WALL_X0)):
        with BuildLine():
            p_l_top = (0.0, 88.5)
            p_l_shoulder = (3.5, 92.2)
            p_crest_l = (6.5, 97.6)
            p_crest_top = (8.1, 98.8)
            p_crest_r = (9.6, 97.3)
            p_r_shoulder = (16.5, 92.0)
            p_r_top = (20.0, 88.5)
            p_r_bot = (20.0, 61.0)
            p_r_step = (15.8, 57.5)
            p_ankle_r = (10.6, 5.2)
            p_ankle_l = (7.8, 3.8)
            p_l_bot = (0.0, 58.0)

            ThreePointArc(p_l_top, (1.1, 91.2), p_l_shoulder)
            Spline(p_l_shoulder, (4.8, 95.3), p_crest_l)
            ThreePointArc(p_crest_l, p_crest_top, p_crest_r)
            Spline(p_crest_r, (12.6, 94.0), p_r_shoulder)
            ThreePointArc(p_r_shoulder, (19.0, 91.0), p_r_top)
            Line(p_r_top, p_r_bot)
            ThreePointArc(p_r_bot, (18.8, 58.3), p_r_step)
            Spline(p_r_step, (13.0, 36.0), (11.2, 18.0), p_ankle_r)
            ThreePointArc(p_ankle_r, (10.0, 0.0), p_ankle_l)
            Spline(p_ankle_l, (3.2, 24.0), (0.6, 44.0), p_l_bot)
            Line(p_l_bot, p_l_top)
        make_face()
    extrude(amount=FRONT_WALL_T)

    # 2. Integrated single side rail on -Y side (Y = 0.0 .. 3.5, Z = 74.0 .. 86.0)
    rail_len = FRONT_WALL_X0 - BRIDGE_INNER_X + 0.5
    rail_cx = (FRONT_WALL_X0 + BRIDGE_INNER_X) / 2.0
    with Locations((rail_cx, RAIL_T_Y / 2.0, J3_SHAFT_Z)):
        Box(rail_len, RAIL_T_Y, BRIDGE_H_Z)

    # 3. Integrated cantilevered back bridge (X = -2.30 .. -0.30, rounded R=6.0 around pivot Y=10.0)
    with BuildPart(mode=Mode.PRIVATE) as back_arm:
        with BuildSketch(Plane.YZ.offset(BRIDGE_OUTER_X)):
            with Locations((J3_CENTER_Y, J3_SHAFT_Z)):
                Circle(BRIDGE_H_Z / 2.0)
            with Locations((J3_CENTER_Y / 2.0, J3_SHAFT_Z)):
                Rectangle(J3_CENTER_Y, BRIDGE_H_Z)
        extrude(amount=BRIDGE_T_X)
    add(back_arm.part)

    # --- STRUCTURAL & ERGONOMIC FILLETS ON THE L-BRACKET ---
    e_l_out = bp.edges().filter_by(Axis.Z).filter_by(
        lambda e: abs(e.center().X - BRIDGE_OUTER_X) < 0.2 and abs(e.center().Y - 0.0) < 0.2
    )
    if e_l_out:
        fillet(e_l_out, radius=1.8)

    e_l_in = bp.edges().filter_by(Axis.Z).filter_by(
        lambda e: abs(e.center().X - BRIDGE_INNER_X) < 0.2 and abs(e.center().Y - RAIL_T_Y) < 0.2
    )
    if e_l_in:
        fillet(e_l_in, radius=0.8)

    e_root = bp.edges().filter_by(Axis.Y).filter_by(
        lambda e: abs(e.center().X - FRONT_WALL_X0) < 0.2 and (abs(e.center().Z - (J3_SHAFT_Z - BRIDGE_H_Z/2)) < 0.2 or abs(e.center().Z - (J3_SHAFT_Z + BRIDGE_H_Z/2)) < 0.2)
    )
    if e_root:
        fillet(e_root, radius=1.5)

    e_root_v = bp.edges().filter_by(Axis.Z).filter_by(
        lambda e: abs(e.center().X - FRONT_WALL_X0) < 0.2 and abs(e.center().Y - RAIL_T_Y) < 0.2
    )
    if e_root_v:
        fillet(e_root_v, radius=0.8)

    # 4. Integrated cylindrical pivot peg pointing in -X (X = -6.50 .. -2.30) + 0.5 mm tip chamfer
    with Locations(Plane.YZ.offset(BRIDGE_OUTER_X - PEG_LEN) * Pos(J3_CENTER_Y, J3_SHAFT_Z)):
        Cylinder(radius=PEG_D / 2.0, height=PEG_LEN + 0.5,
                 align=(Align.CENTER, Align.CENTER, Align.MIN))
    e_peg_tip = bp.edges().filter_by(GeomType.CIRCLE).filter_by(
        lambda e: abs(e.center().X - (BRIDGE_OUTER_X - PEG_LEN)) < 0.2
    )
    if e_peg_tip:
        chamfer(e_peg_tip, length=0.5)

    # --- SUBTRACTIONS ---
    # 5. Elongated teardrop lightening pocket in the shin
    with BuildSketch(Plane.YZ.offset(FRONT_WALL_X0 - 1.0)) as pkt_sk:
        with BuildLine():
            p_top_l = (4.2, 56.5)
            p_top_r = (11.6, 56.5)
            p_tip = (9.0, 15.0)
            Line(p_top_l, p_top_r)
            Spline(p_top_r, (10.7, 36.0), p_tip)
            Spline(p_tip, (5.8, 34.0), p_top_l)
        make_face()
        fillet(pkt_sk.vertices(), radius=1.2)
    extrude(amount=FRONT_WALL_T + 2.0, mode=Mode.SUBTRACT)

    # 6. Clean widened J3 rectangular servo pocket (+0.80 mm taller for wire clearance)
    with Locations((FRONT_WALL_X0 + FRONT_WALL_T / 2.0, J3_CENTER_Y, J3_CENTER_Z)):
        Box(FRONT_WALL_T + 2.0, J3_POCKET_W_Y, J3_POCKET_H_Z, mode=Mode.SUBTRACT)

    # 7. J3 M2 mounting pilot holes (standardized M2)
    for dz in (-J3_SCREW_PITCH / 2.0, +J3_SCREW_PITCH / 2.0):
        with Locations(Plane.YZ.offset(FRONT_WALL_X0 - 0.5) * Pos(J3_CENTER_Y, J3_CENTER_Z + dz)):
            Cylinder(radius=M2_PILOT_D / 2.0, height=FRONT_WALL_T + 1.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

part = bp.part
