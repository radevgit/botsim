# Clinic

Two floors of a clinic: delivery robots carry goods between nurse stations, treatment rooms
and waiting areas, through sliding doors and by two lifts. In the viewer, the floor menu
shows one floor or both side by side.

    cargo run --release -p botsim -- --record clinic.botrec \
        --geometry scenarios/clinic/clinic.geometry.json scenarios/clinic/clinic.toml
    cargo run --release -p botsim-viewer -- clinic.botrec

The walls, doors, places, furniture and people are from floors L1 and L2 of the `clinic` map
of [Open-RMF's demos](https://github.com/open-rmf/rmf_demos) (Apache License 2.0), converted
to botsim's files. The walls, furniture and figures of people are drawn for looks only: the
robots keep off them because the lanes do, and only the doors stop them. The objects outside the building are
left out. The job rate and the door, lift and pick/drop times are assumed.

![The corridors of floors L1 and L2](corridors.png)

The layout file also gives each lane a corridor, except the lanes into and between the lifts:
how far to the left and to the right of the lane a robot's body may go (the `corridor` of a
LIF edge, reference point `CONTOUR`). The widths are measured from the walls and furniture of
the map, at most 2 m a side. People are not counted, so a corridor may run through where one
stands. Tick **Corridors** in the viewer to see them; the robots drive along the lanes
themselves.

The lanes are not the demo's: they are drawn for this scenario, with one lane each way in the
middle corridor and arcs at the bends. Beside each lift entrance is a side spot: a robot
drives straight into a free lift and waits on the side spot while the lift is taken.

The robot's speed, acceleration and turning speed are those of the demo's delivery robot
(`rmf_demos/config/clinic/deliveryRobot_config.yaml`). Its body, 0.57 m wide and 0.97 m
long (assumed, about the size of a hospital delivery robot), fits inside that robot's
circle of 0.6 m radius. Deceleration, height and load are assumed.

The outlines of the furniture and people are traced from above from the 3D models of the
owner OpenRobotics on [Gazebo Fuel](https://app.gazebosim.org/fuel/models), licensed
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) or CC0 1.0: Toilet, CoffeeTable,
DeskChair, OfficeChairGrey, PotatoChipChair, NurseTable, MainTable, Table, MetalCabinet,
MonitorAndKeyboard, CGMVanguard, SurgicalTrolleyMed, IVStand, LitterBin, MopCart2,
VendingMachine, NurseDesk, Nurse, Scrubs, OpScrubs, FemaleVisitor, FemaleVisitorSit, MaleVisitorSit,
MaleVisitorOnPhone, VisitorKidSit, PatientFSit, PatientWheelChair, ElderLadyPatient and
ElderMalePatient.
