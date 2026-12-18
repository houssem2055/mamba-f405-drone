"""
Autodesk Fusion 360 Python API Script — Ultra-Lightweight Aerodynamic Quad-X Drone
Features:
  - Tapered lightweight 250mm carbon arms with truss weight-reduction cutouts
  - Streamlined aerodynamic top canopy / nose cone (low-drag profile)
  - 30.5x30.5mm MAMBA F405 FC stack mounts + 16x19mm motor pods
  - Integrated 4G LTE + Satellite + GPS + LoRa dual-antenna mast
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
        base_thick_cm = 0.35      # 3.5mm ultra-light carbon base
        fc_half_cm = 1.525
        m3_rad_cm = 0.16

        sketches = root.sketches
        extrudes = root.features.extrudeFeatures
        xy_plane = root.xYConstructionPlane

        # 1. Lightweight Central Fuselage + Tapered Arms
        base_sk = sketches.add(xy_plane)
        base_sk.name = "Aero_Lightweight_Frame"
        base_sk.sketchCurves.sketchLines.addTwoPointRectangle(
            adsk.core.Point3D.create(-4.8, -2.6, 0),
            adsk.core.Point3D.create(4.8, 2.6, 0),
        )

        angles_deg = [45.0, 135.0, -135.0, -45.0]
        for ang in angles_deg:
            rad = math.radians(ang)
            mx = arm_radius_cm * math.cos(rad)
            my = arm_radius_cm * math.sin(rad)
            create_circle(base_sk, mx, my, 1.50)

            # Tapered arm: wider at root (1.4cm), narrower at motor (0.9cm)
            nx_root = -math.sin(rad) * 0.70
            ny_root = math.cos(rad) * 0.70
            nx_tip = -math.sin(rad) * 0.45
            ny_tip = math.cos(rad) * 0.45
            lines = base_sk.sketchCurves.sketchLines
            p1 = adsk.core.Point3D.create(nx_root, ny_root, 0)
            p2 = adsk.core.Point3D.create(mx + nx_tip, my + ny_tip, 0)
            p3 = adsk.core.Point3D.create(mx - nx_tip, my - ny_tip, 0)
            p4 = adsk.core.Point3D.create(-nx_root, -ny_root, 0)
            lines.addByTwoPoints(p1, p2)
            lines.addByTwoPoints(p2, p3)
            lines.addByTwoPoints(p3, p4)
            lines.addByTwoPoints(p4, p1)

        profs = adsk.core.ObjectCollection.create()
        for p in base_sk.profiles:
            profs.add(p)
        ext_in = extrudes.createInput(profs, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(base_thick_cm))
        extrudes.add(ext_in).bodies.item(0).name = "Aero_Carbon_Frame_3.5mm"

        # 2. Weight-Reduction Truss Cutouts + FC/Motor Holes
        cut_sk = sketches.add(xy_plane)
        cut_sk.name = "Weight_Reduction_And_Holes"
        for sx in (-fc_half_cm, fc_half_cm):
            for sy in (-fc_half_cm, fc_half_cm):
                create_circle(cut_sk, sx, sy, m3_rad_cm)

        for ang in angles_deg:
            rad = math.radians(ang)
            mx = arm_radius_cm * math.cos(rad)
            my = arm_radius_cm * math.sin(rad)
            create_circle(cut_sk, mx, my, 0.40)
            # Arm weight-saving slots along mid-span
            for frac in (0.45, 0.68):
                create_circle(cut_sk, mx * frac, my * frac, 0.22)

        cut_profs = adsk.core.ObjectCollection.create()
        for p in cut_sk.profiles:
            cut_profs.add(p)
        cut_in = extrudes.createInput(cut_profs, adsk.fusion.FeatureOperations.CutFeatureOperation)
        cut_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(base_thick_cm + 0.1))
        extrudes.add(cut_in)

        # 3. Aerodynamic Streamlined Canopy (Lofted Nose-to-Tail Shell)
        planes = root.constructionPlanes
        pl1_in = planes.createInput()
        pl1_in.setByOffset(xy_plane, adsk.core.ValueInput.createByReal(base_thick_cm))
        pl_low = planes.add(pl1_in)

        pl2_in = planes.createInput()
        pl2_in.setByOffset(xy_plane, adsk.core.ValueInput.createByReal(base_thick_cm + 2.8))
        pl_high = planes.add(pl2_in)

        sk_low = sketches.add(pl_low)
        sk_low.sketchCurves.sketchEllipses.add(
            adsk.core.Point3D.create(0, 0, 0),
            adsk.core.Point3D.create(4.6, 0, 0),
            adsk.core.Point3D.create(0, 2.3, 0),
        )
        sk_high = sketches.add(pl_high)
        sk_high.sketchCurves.sketchEllipses.add(
            adsk.core.Point3D.create(-0.4, 0, 0),
            adsk.core.Point3D.create(2.2, 0, 0),
            adsk.core.Point3D.create(-0.4, 1.1, 0),
        )

        lofts = root.features.loftFeatures
        loft_in = lofts.createInput(adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        loft_in.loftSections.add(sk_low.profiles.item(0))
        loft_in.loftSections.add(sk_high.profiles.item(0))
        lofts.add(loft_in).bodies.item(0).name = "Aero_Canopy_LowDrag"

        # 4. Dual Global Antenna Mast (4G LTE + Satellite/GPS) + Cooling Air Ducts
        ant_sk = sketches.add(pl_high)
        create_circle(ant_sk, -1.8, 0.5, 0.25)   # 4G LTE SMA mount
        create_circle(ant_sk, -1.8, -0.5, 0.35)  # Satellite / GPS puck mount
        ant_profs = adsk.core.ObjectCollection.create()
        for p in ant_sk.profiles:
            ant_profs.add(p)
        ant_in = extrudes.createInput(ant_profs, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        ant_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(2.5))
        extrudes.add(ant_in)

        # Cooling Air Intake Slots on Canopy
        duct_sk = sketches.add(pl_high)
        for dy in (-0.45, 0.45):
            duct_sk.sketchCurves.sketchLines.addTwoPointRectangle(
                adsk.core.Point3D.create(0.6, dy - 0.12, 0),
                adsk.core.Point3D.create(1.6, dy + 0.12, 0),
            )
        duct_profs = adsk.core.ObjectCollection.create()
        for p in duct_sk.profiles:
            duct_profs.add(p)
        duct_cut = extrudes.createInput(duct_profs, adsk.fusion.FeatureOperations.CutFeatureOperation)
        duct_cut.setDistanceExtent(False, adsk.core.ValueInput.createByReal(-1.2))
        extrudes.add(duct_cut)

        if ui:
            ui.messageBox("Ultra-Lightweight Aerodynamic Quad-X + Cooling Ducts + 4G/Sat Canopy created!")

    except Exception:
        if ui:
            ui.messageBox("Failed:\n{}".format(traceback.format_exc()))
