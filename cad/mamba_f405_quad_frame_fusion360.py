"""
Autodesk Fusion 360 Python API Script
Generates a Pro 250mm Quad-X Drone Frame for MAMBA F405 MK2 V2 + GPS/LoRa Mounts.

How to run in Fusion 360:
  1. Open Autodesk Fusion 360
  2. Press Shift + S (Scripts and Add-Ins)
  3. Click '+' next to "My Scripts" -> select this file's folder (cad/)
  4. Select 'mamba_f405_quad_frame_fusion360' and click 'Run'
"""

import math
import adsk.core
import adsk.fusion
import traceback


def create_circle(sketch, cx_cm, cy_cm, radius_cm):
    center = adsk.core.Point3D.create(cx_cm, cy_cm, 0)
    sketch.sketchCurves.sketchCircles.addByCenterRadius(center, radius_cm)


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent

        # Parameters (Fusion 360 internal units are cm: 1 cm = 10 mm)
        arm_radius_cm = 12.5      # 250mm diagonal wheelbase (125mm center-to-motor)
        plate_thick_cm = 0.40     # 4.0mm bottom carbon-fiber plate
        fc_mount_half_cm = 1.525  # 30.5mm x 30.5mm M3 stack spacing
        m3_rad_cm = 0.16          # 3.2mm M3 hole
        motor_mount_r1_cm = 0.80  # 16mm motor pattern
        motor_mount_r2_cm = 0.95  # 19mm motor pattern

        # 1. Create Main Bottom Plate + 4 Quad-X Arms
        sketches = root.sketches
        xy_plane = root.xYConstructionPlane
        base_sketch = sketches.add(xy_plane)
        base_sketch.name = "QuadX_250mm_Base"

        # Center hub (80mm x 60mm)
        p1 = adsk.core.Point3D.create(-4.0, -3.0, 0)
        p2 = adsk.core.Point3D.create(4.0, 3.0, 0)
        base_sketch.sketchCurves.sketchLines.addTwoPointRectangle(p1, p2)

        # 4 Quad-X motor pods at +/- 45 deg, +/- 135 deg
        angles_deg = [45.0, 135.0, -135.0, -45.0]
        for ang in angles_deg:
            rad = math.radians(ang)
            mx = arm_radius_cm * math.cos(rad)
            my = arm_radius_cm * math.sin(rad)
            create_circle(base_sketch, mx, my, 1.6)  # 32mm motor pad

            # Arm beam connecting center to motor pod
            nx = -math.sin(rad) * 0.75
            ny = math.cos(rad) * 0.75
            a1 = adsk.core.Point3D.create(nx, ny, 0)
            a2 = adsk.core.Point3D.create(mx + nx, my + ny, 0)
            a3 = adsk.core.Point3D.create(mx - nx, my - ny, 0)
            a4 = adsk.core.Point3D.create(-nx, -ny, 0)
            lines = base_sketch.sketchCurves.sketchLines
            lines.addByTwoPoints(a1, a2)
            lines.addByTwoPoints(a2, a3)
            lines.addByTwoPoints(a3, a4)
            lines.addByTwoPoints(a4, a1)

        # Extrude Base Plate + Arms
        extrudes = root.features.extrudeFeatures
        all_profiles = adsk.core.ObjectCollection.create()
        for prof in base_sketch.profiles:
            all_profiles.add(prof)
        ext_input = extrudes.createInput(
            all_profiles, adsk.fusion.FeatureOperations.NewBodyFeatureOperation
        )
        ext_input.setDistanceExtent(False, adsk.core.ValueInput.createByReal(plate_thick_cm))
        base_ext = extrudes.add(ext_input)
        base_ext.bodies.item(0).name = "Carbon_Base_Frame_4mm"

        # 2. Cut MAMBA F405 30.5x30.5mm M3 Stack Holes & Motor Holes
        hole_sketch = sketches.add(xy_plane)
        hole_sketch.name = "FC_And_Motor_Holes"
        for sx in (-fc_mount_half_cm, fc_mount_half_cm):
            for sy in (-fc_mount_half_cm, fc_mount_half_cm):
                create_circle(hole_sketch, sx, sy, m3_rad_cm)

        for ang in angles_deg:
            rad = math.radians(ang)
            mx = arm_radius_cm * math.cos(rad)
            my = arm_radius_cm * math.sin(rad)
            create_circle(hole_sketch, mx, my, 0.40)  # 8mm center shaft hole
            for m_ang in (0.0, 90.0, 180.0, 270.0):
                mr = math.radians(m_ang + ang)
                r_pat = motor_mount_r1_cm if int(m_ang) % 180 == 0 else motor_mount_r2_cm
                create_circle(hole_sketch, mx + r_pat * math.cos(mr), my + r_pat * math.sin(mr), m3_rad_cm)

        cut_profiles = adsk.core.ObjectCollection.create()
        for prof in hole_sketch.profiles:
            cut_profiles.add(prof)
        cut_input = extrudes.createInput(
            cut_profiles, adsk.fusion.FeatureOperations.CutFeatureOperation
        )
        cut_input.setDistanceExtent(False, adsk.core.ValueInput.createByReal(plate_thick_cm + 0.1))
        extrudes.add(cut_input)

        # 3. Create Rear GPS + LoRa Mast Mount (Z = +3.5cm)
        mast_sketch = sketches.add(xy_plane)
        mast_sketch.name = "GPS_LoRa_Mast"
        create_circle(mast_sketch, -3.2, 0.0, 0.5)  # 10mm mast base
        mast_prof = mast_sketch.profiles.item(0)
        mast_in = extrudes.createInput(
            mast_prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation
        )
        mast_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(3.5))
        mast_ext = extrudes.add(mast_in)
        mast_ext.bodies.item(0).name = "GPS_LoRa_Mast_35mm"

        if ui:
            ui.messageBox("MAMBA F405 250mm Quad-X 3D Frame generated successfully!")

    except Exception:
        if ui:
            ui.messageBox("Failed:\n{}".format(traceback.format_exc()))
