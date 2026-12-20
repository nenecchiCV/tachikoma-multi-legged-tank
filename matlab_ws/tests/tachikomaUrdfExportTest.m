classdef tachikomaUrdfExportTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addWorkspacePaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                rootDir, IncludingSubfolders=true));
        end
    end

    methods (Test)
        function testGeneratedUrdfMatchesSkeletonMassesAndGeometry(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            urdfPath = fullfile(fileparts(rootDir), 'rl_ws', 'assets', 'urdf', 'tachikoma.urdf');
            testCase.verifyTrue(isfile(urdfPath));
            skeleton = tachikomaSkeletonParams();
            model = readUrdfModel(urdfPath);

            urdfHipRollCarrierMass = 1e-6;
            testCase.verifyEqual(model.totalMass, skeleton.massFrame + 4 * urdfHipRollCarrierMass, AbsTol=1e-12);
            testCase.verifyEqual(model.linkMass('base_link'), skeleton.bodyMasses.torsoAssembly, AbsTol=1e-12);
            expectedLegMass = skeleton.legMasses.hipCluster + skeleton.legMasses.thigh + ...
                skeleton.legMasses.shin + skeleton.legMasses.wheelUnit;
            legNames = ["front_left", "front_right", "rear_left", "rear_right"];
            for leg = 1:4
                prefix = legNames(leg);
                legMass = model.linkMass(prefix + "_hip_cluster") + model.linkMass(prefix + "_hip_roll_link") + ...
                    model.linkMass(prefix + "_thigh") + model.linkMass(prefix + "_shin") + model.linkMass(prefix + "_wheel");
                testCase.verifyEqual(legMass, expectedLegMass + urdfHipRollCarrierMass, AbsTol=1e-12);
                fixedJoint = model.joint(prefix + "_hip_cluster_fixed");
                testCase.verifyEqual(fixedJoint.xyz, skeleton.geometry.hipPositions(leg, :), AbsTol=1e-12);
                wheelSphere = model.collisionSphereRadius(prefix + "_wheel");
                testCase.verifyEqual(wheelSphere, skeleton.geometry.wheelRadius, AbsTol=1e-12);
            end
        end

        function testJointLimitsAndKneeConversionMetadata(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            urdfPath = fullfile(fileparts(rootDir), 'rl_ws', 'assets', 'urdf', 'tachikoma.urdf');
            skeleton = tachikomaSkeletonParams();
            model = readUrdfModel(urdfPath);
            legNames = ["front_left", "front_right", "rear_left", "rear_right"];
            for leg = 1:4
                prefix = legNames(leg);
                roll = model.joint(prefix + "_hip_roll");
                pitch = model.joint(prefix + "_hip_pitch");
                knee = model.joint(prefix + "_knee_relative");
                testCase.verifyEqual(rad2deg([roll.lower, roll.upper]), ...
                    skeleton.joints.hipRoll.limitDeg, AbsTol=1e-10);
                testCase.verifyEqual(rad2deg([pitch.lower, pitch.upper]), ...
                    skeleton.joints.hipPitch.limitDeg, AbsTol=1e-10);
                if leg <= 2
                    expectedKnee = [-skeleton.joints.knee.limitDeg(2), -skeleton.joints.knee.limitDeg(1)];
                else
                    expectedKnee = skeleton.joints.knee.limitDeg;
                end
                testCase.verifyEqual(rad2deg([knee.lower, knee.upper]), expectedKnee, AbsTol=1e-10);
                testCase.verifyEqual(knee.axis, [0, -1, 0], AbsTol=1e-15);
            end
            source = fileread(urdfPath);
            testCase.verifyTrue(contains(source, 'kneeRelativeConversion="qRel=qAbs-qHip"'));
            testCase.verifyTrue(contains(source, 'RepeatMax24-27Hub'));
        end

        function testExportIsDeterministic(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            generated = generateTachikomaUrdf(fullfile(fixture.Folder, 'tachikoma.urdf'));
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            committed = fullfile(fileparts(rootDir), 'rl_ws', 'assets', 'urdf', 'tachikoma.urdf');
            testCase.verifyEqual(fileread(generated), fileread(committed));
        end
    end
end

function model = readUrdfModel(path)
doc = xmlread(path);
linkNodes = doc.getElementsByTagName('link');
massMap = containers.Map('KeyType', 'char', 'ValueType', 'double');
sphereMap = containers.Map('KeyType', 'char', 'ValueType', 'double');
totalMass = 0.0;
for k = 0:linkNodes.getLength() - 1
    link = linkNodes.item(k);
    name = char(link.getAttribute('name'));
    massNodes = link.getElementsByTagName('mass');
    if massNodes.getLength() > 0
        mass = str2double(massNodes.item(0).getAttribute('value'));
        massMap(name) = mass;
        totalMass = totalMass + mass;
    end
    spheres = link.getElementsByTagName('sphere');
    if spheres.getLength() > 0
        sphereMap(name) = str2double(spheres.item(0).getAttribute('radius'));
    end
end
jointNodes = doc.getElementsByTagName('joint');
jointMap = containers.Map('KeyType', 'char', 'ValueType', 'any');
for k = 0:jointNodes.getLength() - 1
    joint = jointNodes.item(k);
    name = char(joint.getAttribute('name'));
    data = struct('lower', NaN, 'upper', NaN, 'axis', [NaN, NaN, NaN], 'xyz', [NaN, NaN, NaN]);
    origins = joint.getElementsByTagName('origin');
    if origins.getLength() > 0
        data.xyz = str2num(char(origins.item(0).getAttribute('xyz'))); %#ok<ST2NM>
    end
    axes = joint.getElementsByTagName('axis');
    if axes.getLength() > 0
        data.axis = str2num(char(axes.item(0).getAttribute('xyz'))); %#ok<ST2NM>
    end
    limits = joint.getElementsByTagName('limit');
    if limits.getLength() > 0
        if limits.item(0).hasAttribute('lower')
            data.lower = str2double(limits.item(0).getAttribute('lower'));
            data.upper = str2double(limits.item(0).getAttribute('upper'));
        end
    end
    jointMap(name) = data;
end
model = struct('totalMass', totalMass, ...
    'linkMass', @(name) massMap(char(name)), ...
    'collisionSphereRadius', @(name) sphereMap(char(name)), ...
    'joint', @(name) jointMap(char(name)));
end
