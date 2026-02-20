%definition of class for robot
classdef Kuka

    %its properties
    properties
        Config
        Velocities
        MaximumVelocity
        Hpseud
        Pinvlimits

        Path
        TotalPathTime
        Traj

        IntegralError
        Ki
        Kp

        Blist
        Tb0
        M0e

        ErrorTwistHistory
    end

    methods
        %initialize the class
        function kuka = Kuka(initialConfig, initialVelocities, maxV, Hpseud, Blist, Tb0, M0e, Kp, Ki, pinvlimits)
            kuka.Config = initialConfig;
            kuka.Velocities = initialVelocities;
            kuka.MaximumVelocity = maxV;
            kuka.Hpseud = Hpseud;
            kuka.Blist = Blist;
            kuka.Tb0 = Tb0;
            kuka.M0e = M0e;
            kuka.Path = [];
            kuka.Traj = {};
            kuka.TotalPathTime = 0;

            kuka.IntegralError = zeros(6,1);
            kuka.Kp = Kp;
            kuka.Ki = Ki;

            kuka.Pinvlimits = pinvlimits;
        end

        % these are just a bunch of methods for convinience(you can guess their function from name)

        function [thetalist] = getArmThetaList(kuka)
            thetalist = kuka.Config(4:8);
        end

        function [thetalistvel] = getArmVelocities(kuka)
            thetalistvel = kuka.Velocities(5:9);
        end

        function [thetalist] = getFrameThetaList(kuka)
            thetalist = kuka.Config(9:12);
        end
        
        function [pos] = getFramePos(kuka)
            pos = kuka.Config(1:3);
        end
        
        function [thetalistvel] = getFrameVelocities(kuka)
            thetalistvel = kuka.Velocities(1:4);
        end
        
        function [kuka] = setFrameThetaList(kuka, newThetaList)
            kuka.Config = [kuka.Config(1:8) newThetaList, kuka.Config(13)];
        end
        function [kuka] = setFramePos(kuka, newPos)
            kuka.Config = [newPos, kuka.Config(4:13)];
        end
        function [kuka] = setArmThetaList(kuka, newThetaList)
            kuka.Config = [kuka.Config(1:3) newThetaList, kuka.Config(9:13)];
        end

        % this limits joints velocities to maxV value that you can change
        % from the index file
        function [kuka] = boundVelocities(kuka)
            for i=1:9
                kuka.Velocities(i) = min(kuka.MaximumVelocity, kuka.Velocities(i));
                kuka.Velocities(i) = max(-kuka.MaximumVelocity, kuka.Velocities(i));
            end
        end

        % this is a small improvement over default euler step since I added
        % bounding of the velocities
        function [kuka] = EulerStep(kuka, dt)
            kuka = kuka.boundVelocities();
            Vb = kuka.Hpseud * kuka.getFrameVelocities();
            kuka = kuka.setFramePos(kuka.getFramePos() + (dt* Vb)');
            kuka = kuka.setFrameThetaList(kuka.getFrameThetaList() + dt* kuka.getFrameVelocities()');
            kuka = kuka.setArmThetaList(kuka.getArmThetaList() + dt* kuka.getArmVelocities()');
        end


        %this method creates trajectory from Xstart to Xend SE3
        %configurations in a given time with the given gripstate\
        % allows to continuous calls.
        function [kuka] = addToPath(kuka, Xstart, Xend, t, dt, k, gripstate)
            kuka.TotalPathTime = kuka.TotalPathTime + t;
            %using default function
            traj = ScrewTrajectory(Xstart, Xend, t, t/dt*k,5);
            kuka.Traj = [kuka.Traj, traj];
            for i=1:t/dt*k
                frame = traj{i};
                %packing SE3 into 1x16 vec
                kuka.Path = [kuka.Path;
                    frame(1, 1:3) frame(2, 1:3) frame(3, 1:3) frame(1:3, 4)' gripstate];
            end
        end


        % This is simple Forward dinamics similar to examples
        function [T] = getCurrentActualTse(kuka)
            framePos = kuka.getFramePos();
            Rsb = rotz(framePos(1) * 180/pi);
            Tsb = [Rsb [framePos(2);framePos(3);0.0963]; 0 0 0 1];
            Ts0 = Tsb * kuka.Tb0;
            T = Ts0 * FKinBody(kuka.M0e, kuka.Blist, kuka.getArmThetaList()');
        end

        % tests joints limit by comparing them with Cap values and putting
        %  into Je zero values if out of bounds
        function [Je, changed] = testJointLimits(kuka, Je, velocities, dt)
            %previousTheta = kuka.getArmThetaList();
            kuka.Velocities = velocities;
            kuka = kuka.EulerStep(dt);
            theta = kuka.getArmThetaList();
            changed = 0;
            if theta(1) > pi || theta(1) < -pi
                Je = [Je(:,1:4) zeros(6,1) Je(:,6:9)];
                changed = 1;
            end
            if theta(2) > pi/2 || theta(2) < -pi/2
                Je = [Je(:,1:5) zeros(6,1) Je(:,7:9)];
                changed = 1;
            end
            if theta(3) > 2 || theta(3) < -2%&& previousTheta(3) < theta(3)
                Je = [Je(:,1:6) zeros(6,1) Je(:,8:9)];
                changed = 1;
            end
            if theta(4) > pi/2 || theta(4) < -pi/2 %&& previousTheta(4) < theta(4)
                Je = [Je(:,1:7) zeros(6,1) Je(:,9)];
                changed = 1;
            end
            if theta(5) > pi/2 || theta(5) < -pi/2 %&& previousTheta(4) < theta(4)
                Je = [Je(:,1:8) zeros(6,1) ];
                changed = 1;
            end
        
        end
        
        % feedforward PI controller
        function [kuka] = feedforwardControl(kuka, time, dt, useFeedForward)
            X = kuka.getCurrentActualTse();
            Xd = kuka.Traj{round(time/dt)};
            Xdnext = kuka.Traj{round(time/dt)+1};
            %Error twist
            Xerr = se3ToVec(MatrixLog6(TransInv(X) * Xd));
            %saves all errors to a matrix
            kuka.ErrorTwistHistory(round(time/dt), :) = Xerr'; 

            %desired twist
            Vd = se3ToVec(1/dt * MatrixLog6(TransInv(Xd) * Xdnext));
            V = [0 0 0 0 0 0]';

            kuka.IntegralError = kuka.IntegralError + Xerr*dt;
            % gives you option to turn off the feedforward part
            if useFeedForward == 1
                V = Adjoint(TransInv(X) * Xd) * Vd + kuka.Kp * Xerr + kuka.Ki * kuka.IntegralError;
            else
                V = kuka.Kp * Xerr + kuka.Ki * kuka.IntegralError;
            end

            % getting jbase by converting some values from Hpseud
            F6 = [zeros(2,4);kuka.Hpseud;zeros(1,4)];
            Teb = TransInv(kuka.Tb0 * FKinBody(kuka.M0e, kuka.Blist, kuka.getArmThetaList()'));
            Jbase = Adjoint(Teb) * F6;

            Je = [ Jbase JacobianBody(kuka.Blist, kuka.getArmThetaList()')];
            velocities = pinv(Je, kuka.Pinvlimits) * V;

            %joint limits test
            [Je, changed ] = kuka.testJointLimits(Je, velocities, dt);
            if changed == 1
                velocities = pinv(Je, kuka.Pinvlimits) * V;
            end

            kuka.Velocities = velocities;

        end


    end
end