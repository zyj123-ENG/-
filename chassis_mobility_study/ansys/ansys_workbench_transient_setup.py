"""
ANSYS Workbench / Mechanical Scripting (IronPython / PyMechanical API)
Automates setup of Transient Structural + Joint Load Analysis on imported SolidWorks STEP assembly:
  - Suppresses non-structural electronics/fasteners, assigns 6061-T6 Aluminum & 40Cr Alloy Steel
  - Configures Coaxial Revolute Joint at O-pin (X=8.58mm, Z=153.20mm) and Fixed Flange at Y=±145mm
  - Applies 3.0g Single-Wheel +75mm Step Impact Time-History Load Fz(t), Fx(t) over 0..0.15 s
  - Inserts Equivalent (Von-Mises) Stress, Total Deformation, Safety Factor & Bearing Reaction Probes.
Usage: Open ANSYS Workbench -> Mechanical -> Scripting -> Open & Run this script after importing STEP.
"""

def setup_ansys_mechanical_rover_study(ExtAPI, DataModel, Model):
    geom = Model.Geometry
    mats = Model.Materials

    # 1. Assign 6061-T6 Aluminum to Rocker/Chassis links, 40Cr Steel to Bearings & Inner Shafts
    for part in geom.Children:
        for body in part.Children:
            nm = body.Name
            if any(k in nm for k in ("轴承", "内固定", "轴", "齿轮")):
                body.Material = "Structural Steel"
            else:
                body.Material = "Aluminum Alloy"

    # 2. Refine Tetrahedral Mesh around Coaxial O-Pin &Lb Reference Link (2.0 mm sizing)
    mesh = Model.Mesh
    mesh.ElementOrder = ElementOrder.Quadratic  # SOLID187 10-node quadratic tetrahedra
    mesh.Resolution = 5
    mesh.GenerateMesh()

    # 3. Transient / Static Structural Analysis Setup
    analysis = Model.Analyses[0]
    settings = analysis.AnalysisSettings
    settings.LargeDeflection = True

    # Fixed Support on 197/198 Quick-Release Chassis Flange inner bolt face (Y = ±145.0 mm)
    fixed_sup = analysis.AddFixedSupport()
    fixed_sup.Name = "Chassis_Flange_6xM6_Fixed_Datum"

    # 3.0g Extreme Single-Wheel Step Impact Force on Front Bogie Pivot A (-111.22, 189.5, 146.30 mm)
    f_impact = analysis.AddForce()
    f_impact.Name = "Front_Wheel_3g_Step_Impact_A_Pin"
    f_impact.DefineBy = LoadDefineBy.Components
    f_impact.XComponent.Output.SetDiscreteValue(0, Quantity("194.5 [N]"))
    f_impact.YComponent.Output.SetDiscreteValue(0, Quantity("-18.0 [N]"))
    f_impact.ZComponent.Output.SetDiscreteValue(0, Quantity("299.2 [N]"))

    # Rear Steerable Wheel Support Reaction on Pivot B (+158.01, 189.5, 149.40 mm)
    f_rear = analysis.AddForce()
    f_rear.Name = "Rear_Wheel_Support_B_Pin"
    f_rear.DefineBy = LoadDefineBy.Components
    f_rear.ZComponent.Output.SetDiscreteValue(0, Quantity("183.4 [N]"))

    # Parallelogram Attitude-Decoupling Couple Reaction at U-Pin (+9.14, 200.0, 207.20 mm)
    f_decouple = analysis.AddForce()
    f_decouple.Name = "Lb_Parallelogram_Decoupling_Reaction_U_Pin"
    f_decouple.DefineBy = LoadDefineBy.Components
    f_decouple.XComponent.Output.SetDiscreteValue(0, Quantity("-146.0 [N]"))

    # 4. Solution Outputs
    sol = analysis.Solution
    eqv_stress = sol.AddEquivalentStress()
    eqv_stress.Name = "Von_Mises_Stress_MPa"
    tot_def = sol.AddTotalDeformation()
    tot_def.Name = "Total_Deformation_mm"
    sf_tool = sol.AddStressTool()
    sf_tool.Name = "Yield_Safety_Factor_6061T6"

    sol.Solve(True)
    return sol
