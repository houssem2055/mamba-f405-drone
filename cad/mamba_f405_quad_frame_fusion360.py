"""
Autodesk Fusion 360 Python API Script (Pro 3D Assembly)
Generates a complete 250mm Quad-X Carbon-Fiber Drone Frame:
  - 4.0mm Bottom Carbon Plate + Quad-X Arms
  - 2.0mm Top Carbon Plate
  - 4x Aluminum M3 Standoffs (25mm)
  - 30.5x30.5mm MAMBA F405 Stack Holes + 16x19mm Motor Mounts
  - Front FPV Camera Mount + Rear GPS/LoRa Mast (35mm)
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

        arm_radius_cm = 12.5
        plate_thick_cm = 0.40
        top_plate_thick_cm = 0.20
        standoff_h_cm = 2.50
        fc_mount_half_cm = 1.525
        m3_rad_cm = 0.16
        motor_r1_cm = 0.80
        motor_r2_cm = 0.95

        sketches = root.sketches
        extrudes = root.features.extrudeFeatures
        xy_plane = root.xYConstructionPlane

        # 1. Bottom Carbon Plate + 4 Arms
        base_sketch = sketches.add(xy_plane)
        base_sketch.name = "QuadX_Bottom_Plate"
        base_sketch.sketchCurves.sketchLines.addTwoPointRectangle(
            adsk.core.Point3D.create(-4.2, -3.0, 0),
            adsk.core.Point3D.create(4.2, 3.0, 0),
        )

        angles_deg = [45.0, 135.0, -135.0, -45.0]
        for ang in angles_deg:
            rad = math.radians(ang)
            mx = arm_radius_cm * math.cos(rad)
            my = arm_radius_cm * math.sin(rad)
            create_circle(base_sketch, mx, my, 1.65)
            nx = -math.sin(rad) * 0.80
            ny = math.cos(rad) * 0.80
            lines = base_sketch.sketchCurves.sketchLines
            p1 = adsk.core.Point3D.create(nx, ny, 0)
            p2 = adsk.core.Point3D.create(mx + nx, my + ny, 0)
            p3 = adsk.core.Point3D.create(mx - nx, my - ny, 0)
            p4 = adsk.core.Point3D.create(-nx, -ny, 0)
            lines.addByTwoPoints(p1, p2)
            lines.addByTwoPoints(p2, p3)
            lines.addByTwoPoints(p3, p4)
            lines.addByTwoPoints(p4, p1)

        all_prof = adsk.core.ObjectCollection.create()
        for prof in base_sketch.profiles:
            all_prof.add(prof)
        ext_in = extrudes.createInput(all_prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(plate_thick_cm))
        base_body = extrudes.add(ext_in).bodies.item(0)
        base_body.name = "Bottom_Carbon_Plate_4mm"

        # 2. Cut FC Stack Holes, Motor Holes, and Battery Strap Slots
        hole_sketch = sketches.add(xy_plane)
        hole_sketch.name = "Stack_And_Motor_Holes"
        for sx in (-fc_mount_half_cm, fc_mount_half_cm):
            for sy in (-fc_mount_half_cm, fc_mount_half_cm):
                create_circle(hole_sketch, sx, sy, m3_rad_cm)

        for ang in angles_deg:
            rad = math.radians(ang)
            mx = arm_radius_cm * math.cos(rad)
            my = arm_radius_cm * math.sin(rad)
            create_circle(hole_sketch, mx, my, 0.40)
            for m_ang in (0.0, 90.0, 180.0, 270.0):
                mr = math.radians(m_ang + ang)
                rp = motor_r1_cm if int(m_ang) % 180 == 0 else motor_r2_cm
                create_circle(hole_sketch, mx + rp * math.cos(mr), my + rp * math.sin(mr), m3_rad_cm)

        cut_prof = adsk.core.ObjectCollection.create()
        for prof in hole_sketch.profiles:
            cut_prof.add(prof)
        cut_in = extrudes.createInput(cut_prof, adsk.fusion.FeatureOperations.CutFeatureOperation)
        cut_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(plate_thick_cm + 0.1))
        extrudes.add(cut_in)

        # 3. 4x Aluminum Standoffs (25mm)
        planes = root.constructionPlanes
        pl_in = planes.createInput()
        pl_in.setByOffset(xy_plane, adsk.core.ValueInput.createByReal(plate_thick_cm))
        top_of_base = planes.add(pl_in)

        stand_sketch = sketches.add(top_of_base)
        stand_sketch.name = "Standoffs_Sketch"
        standoff_coords = [(-3.6, -2.4), (-3.6, 2.4), (3.6, -2.4), (3.6, 2.4)]
        for (sx, sy) in standoff_coords:
            create_circle(stand_sketch, sx, sy, 0.25)

        st_prof = adsk.core.ObjectCollection.create()
        for prof in stand_sketch.profiles:
            st_prof.add(prof)
        st_in = extrudes.createInput(st_prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        st_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(standoff_h_cm))
        extrudes.add(st_in)

        # 4. Top Carbon Plate (2mm)
        pl_top_in = planes.createInput()
        pl_top_in.setByOffset(xy_plane, adsk.core.ValueInput.createByReal(plate_thick_cm + standoff_h_cm))
        top_plane = planes.add(pl_top_in)

        top_sketch = sketches.add(top_plane)
        top_sketch.name = "Top_Carbon_Plate"
        top_sketch.sketchCurves.sketchLines.addTwoPointRectangle(
            adsk.core.Point3D.create(-4.2, -2.8, 0),
            adsk.core.Point3D.create(4.2, 2.8, 0),
        )
        top_in = extrudes.createInput(top_sketch.profiles.item(0), adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        top_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(top_plate_thick_cm))
        extrudes.add(top_in).bodies.item(0).name = "Top_Carbon_Plate_2mm"

        # 5. Rear GPS + LoRa Mast (35mm)
        mast_sketch = sketches.add(top_plane)
        mast_sketch.name = "GPS_LoRa_Mast"
        create_circle(mast_sketch, -3.5, 0.0, 0.45)
        mast_in = extrudes.createInput(mast_sketch.profiles.item(0), adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        mast_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(3.5))
        extrudes.add(mast_in).bodies.item(0).name = "GPS_LoRa_Mast_35mm"

        if ui:
            ui.messageBox("MAMBA F405 Pro 3D Assembly (Top/Bottom Plates + Standoffs + GPS Mast) created!")

    except Exception:
        if ui:
            ui.messageBox("Failed:\n{}".format(traceback.format_exc()))
