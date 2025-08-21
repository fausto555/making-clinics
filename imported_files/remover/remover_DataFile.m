% Simscape(TM) Multibody(TM) version: 24.2

% This is a model data file derived from a Simscape Multibody Import XML file using the smimport function.
% The data in this file sets the block parameter values in an imported Simscape Multibody model.
% For more information on this file, see the smimport function help page in the Simscape Multibody documentation.
% You can modify numerical values, but avoid any other changes to this file.
% Do not add code to this file. Do not edit the physical units shown in comments.

%%%VariableName:smiDataRemover


%============= RigidTransform =============%

%Initialize the RigidTransform structure array by filling in null values.
smiDataRemover.RigidTransform(7).translation = [0.0 0.0 0.0];
smiDataRemover.RigidTransform(7).angle = 0.0;
smiDataRemover.RigidTransform(7).axis = [0.0 0.0 0.0];
smiDataRemover.RigidTransform(7).ID = "";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiDataRemover.RigidTransform(1).translation = [0 -81.000000000000014 81.900000000000006];  % mm
smiDataRemover.RigidTransform(1).angle = 2.0943951023931953;  % rad
smiDataRemover.RigidTransform(1).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiDataRemover.RigidTransform(1).ID = "B[remover_platform-1:-:manopola-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiDataRemover.RigidTransform(2).translation = [7.7246470102322678e-15 -1.8430698897096847e-14 119.83053534752119];  % mm
smiDataRemover.RigidTransform(2).angle = 3.1415926535897931;  % rad
smiDataRemover.RigidTransform(2).axis = [1 2.1970778261103457e-33 3.0345279351153489e-17];
smiDataRemover.RigidTransform(2).ID = "F[remover_platform-1:-:manopola-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiDataRemover.RigidTransform(3).translation = [12.5 430 334.49999999999994];  % mm
smiDataRemover.RigidTransform(3).angle = 2.0943951023931953;  % rad
smiDataRemover.RigidTransform(3).axis = [0.57735026918962584 -0.57735026918962584 0.57735026918962584];
smiDataRemover.RigidTransform(3).ID = "B[remover_base-1:-:remover_platform-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiDataRemover.RigidTransform(4).translation = [12.5 -5.6843418860808015e-14 -350];  % mm
smiDataRemover.RigidTransform(4).angle = 1.5707963267948966;  % rad
smiDataRemover.RigidTransform(4).axis = [-7.8504622934188758e-17 7.8504622934188758e-17 1];
smiDataRemover.RigidTransform(4).ID = "F[remover_base-1:-:remover_platform-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiDataRemover.RigidTransform(5).translation = [-115.00000000000001 -75.000000000000014 25];  % mm
smiDataRemover.RigidTransform(5).angle = 2.0943951023931953;  % rad
smiDataRemover.RigidTransform(5).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiDataRemover.RigidTransform(5).ID = "B[remover_base-1:-:remover_container-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiDataRemover.RigidTransform(6).translation = [-115.00000000000001 -75.000000000000014 -3.5527136788005009e-15];  % mm
smiDataRemover.RigidTransform(6).angle = 2.0943951023931953;  % rad
smiDataRemover.RigidTransform(6).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiDataRemover.RigidTransform(6).ID = "F[remover_base-1:-:remover_container-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiDataRemover.RigidTransform(7).translation = [0 0.430 0];  % mm
smiDataRemover.RigidTransform(7).angle = 0;  % rad
smiDataRemover.RigidTransform(7).axis = [0 0 0];
smiDataRemover.RigidTransform(7).ID = "RootGround[remover_base-1]";


%============= Solid =============%
%Center of Mass (CoM) %Moments of Inertia (MoI) %Product of Inertia (PoI)

%Initialize the Solid structure array by filling in null values.
smiDataRemover.Solid(4).mass = 0.0;
smiDataRemover.Solid(4).CoM = [0.0 0.0 0.0];
smiDataRemover.Solid(4).MoI = [0.0 0.0 0.0];
smiDataRemover.Solid(4).PoI = [0.0 0.0 0.0];
smiDataRemover.Solid(4).color = [0.0 0.0 0.0];
smiDataRemover.Solid(4).opacity = 0.0;
smiDataRemover.Solid(4).ID = "";

%Inertia Type - Custom
%Visual Properties - Simple
smiDataRemover.Solid(1).mass = 0.81180799999999997;  % kg
smiDataRemover.Solid(1).CoM = [0 0 37.000906618313692];  % mm
smiDataRemover.Solid(1).MoI = [3355.9431246660652 5975.3376846660658 7661.6653013333425];  % kg*mm^2
smiDataRemover.Solid(1).PoI = [0 0 0];  % kg*mm^2
smiDataRemover.Solid(1).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiDataRemover.Solid(1).opacity = 1;
smiDataRemover.Solid(1).ID = "remover_container*:*Default";

%Inertia Type - Custom
%Visual Properties - Simple
smiDataRemover.Solid(2).mass = 0.12352160494784743;  % kg
smiDataRemover.Solid(2).CoM = [0 0 50.456496733493353];  % mm
smiDataRemover.Solid(2).MoI = [116.27125720133732 123.10961409279972 26.58975559187494];  % kg*mm^2
smiDataRemover.Solid(2).PoI = [0 0 0];  % kg*mm^2
smiDataRemover.Solid(2).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiDataRemover.Solid(2).opacity = 1;
smiDataRemover.Solid(2).ID = "remover_platform*:*Default";

%Inertia Type - Custom
%Visual Properties - Simple
smiDataRemover.Solid(3).mass = 0.013296721870007629;  % kg
smiDataRemover.Solid(3).CoM = [0 0 5.14769359013812];  % mm
smiDataRemover.Solid(3).MoI = [2.2433465093609115 2.2433465093609106 1.5831371056210086];  % kg*mm^2
smiDataRemover.Solid(3).PoI = [0 0 0];  % kg*mm^2
smiDataRemover.Solid(3).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiDataRemover.Solid(3).opacity = 1;
smiDataRemover.Solid(3).ID = "manopola*:*Default";

%Inertia Type - Custom
%Visual Properties - Simple
smiDataRemover.Solid(4).mass = 1.7278703540569946;  % kg
smiDataRemover.Solid(4).CoM = [0 48.729703199583717 92.980866912174221];  % mm
smiDataRemover.Solid(4).MoI = [25956.947874034286 24315.234732899848 9953.2489924853635];  % kg*mm^2
smiDataRemover.Solid(4).PoI = [-6782.0220536052784 0 0];  % kg*mm^2
smiDataRemover.Solid(4).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiDataRemover.Solid(4).opacity = 1;
smiDataRemover.Solid(4).ID = "remover_base*:*Default";


%============= Joint =============%
%X Revolute Primitive (Rx) %Y Revolute Primitive (Ry) %Z Revolute Primitive (Rz)
%X Prismatic Primitive (Px) %Y Prismatic Primitive (Py) %Z Prismatic Primitive (Pz) %Spherical Primitive (S)
%Constant Velocity Primitive (CV) %Lead Screw Primitive (LS)
%Position Target (Pos)

%Initialize the CylindricalJoint structure array by filling in null values.
smiDataRemover.CylindricalJoint(1).Rz.Pos = 0.0;
smiDataRemover.CylindricalJoint(1).Pz.Pos = 0.0;
smiDataRemover.CylindricalJoint(1).ID = "";

smiDataRemover.CylindricalJoint(1).Rz.Pos = -67.26054029276159;  % deg
smiDataRemover.CylindricalJoint(1).Pz.Pos = 0;  % mm
smiDataRemover.CylindricalJoint(1).ID = "[remover_platform-1:-:manopola-1]";

