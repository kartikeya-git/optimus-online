# Rover 235 Mk II

Open Rover_MkII_Assembly.pdf first. This is an unprinted, digitally checked FDM prototype based on the supplied robot artwork.

1. Print Fit_test/00_Fit.3mf first. For separate files, use STL/13_Test.stl and both STLs in Fit_test. Try an M3 × 18 button-head screw and tune the clearance before printing the full set.
2. Print either the three 3MF layouts in Plates or the 21 numbered parts 01–12 in STL. The layouts are in millimetres. They have no embedded support structures, machine profile or toolpaths.
3. Assemble with M3 × 0.5 screws as shown in the guide. Obtain ten 16 mm, two 18 mm and eight 20 mm screws. An extra 18 mm screw is useful for the test hinge. Tap the pilot holes before assembly.
4. Keep wheel hubs removable for hinge adjustments. The seated screw length into the receiving plastic is 7 mm for the neck, shoulders and wheels, 9 mm for the waist, 6 mm for hips and wrists, 4 mm for elbows, 4.1 mm for knees and 3.7 mm for ankles. Check thread depth with the actual screws. Stop if a screw bottoms out.

Rover_MkII.step contains 21 independent, named CAD solids in the assembled pose. The STEP assembly has no motion constraints. Rover_MkII.blend contains the hierarchy, local pivot axes and rotation limits. Rover_MkII.glb is the color model for inspection in a 3D viewer. The GLB, viewer and Blender scene include the 20 screws as visual references. Their threads are simplified. The print files and STEP omit screws. The color separations illustrate a paint scheme. Small surface details, particularly around the eyes, tread and vents, may soften with a 0.4 mm nozzle.

## Inspecting the model

Open Rover_MkII_Viewer.html locally in a browser with WebGL 2. The file contains its own display meshes and needs no network connection. Drag to orbit, scroll to zoom, and shift-drag to pan. On touchscreens use a two-finger pinch. Use A and B for independent left and right controls. The neutral position matches the 235 mm CAD assembly. The stance and reach presets show the articulation. Each wheel turns about its own tilted axle. M3 X-ray shows the fasteners by length. Unpainted shows the modeled relief. The assembly slider resets joint angles and hides the hardware. Use the guide for the physical assembly sequence.

This is a poseable, non-transforming figure. Fingers and forearm accessories are integral. Assumed dimensions include the unseen mating faces, fastener locations and body depth. The revised panels, helm, radiator, shoulders and leg armor follow the second reference sheet. Upper and lower shin tires differ in radius and width. Keep them in their numbered positions. Apply the colors after printing. Mask the bores, contact faces, wheels and tapped threads as needed.

## Regenerating the geometry

The editable build123d model is rover.py. Work in a copy of this folder because regeneration replaces the corresponding outputs. Run the commands from the extracted folder with Python 3.12 in a virtual environment.

```
python -m pip install -r requirements.txt
python rover.py
python rover.py step
python fit.py
python plates.py
python validate.py
python screws.py
python posecheck.py
```

The default script tessellates build123d primitives and uses Manifold for printable mesh booleans. The step command performs the analytic booleans in OpenCascade separately. The shapes share the same construction dimensions. The mesh path also writes assembled PLYs and a preview GLB into work. The supplied Blender scene, colored GLB, guide and renders are separate presentation files.

The dimensions CLEAR, PILOT and HEAD in rover.py are diameters in mm. The 0.30 mm side clearances in the fork joints are defined by the cheek and tongue positions. If you change the scale, keep hardware interfaces matched to your screws. Recheck the screw axes and update the test pieces and plate spacing after geometry changes.

Mesh_checks.csv records the individual STL results. validate.py uses the assembled PLYs to check neutral interference, selected insertion paths, isolated joint travel and wheel rotation. screws.py checks nominal head, shank and pilot envelopes. Drive-path contacts indicate which neighboring parts to leave off or move during installation. posecheck.py checks all three viewer presets, including nominal M3 screw envelopes. The viewer does not detect collisions between presets. None of these tests predicts print defects, strength, balance, friction or wear.
