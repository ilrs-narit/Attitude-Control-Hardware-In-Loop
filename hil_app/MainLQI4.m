function MainLQI4(app)
    clc;
    fprintf("Entered Loop Test\n");

    %% Load the same 10-state plant/weights used by MPC
    % ctrl = load('Ctrl.mat');
    % plantT = ctrl.Ts;
    plantT = 2.00;

    %% Geometry / physical params
    cxy = cosd(60)*cosd(45);
    cz  = cosd(60);

    c1 = [-cxy; -cxy; cz];
    c2 = [-cxy;  cxy; cz];
    c3 = [ cxy;  cxy; cz];
    c4 = [ cxy; -cxy; cz];

    b1 = [ 0.3;  0.3; 0];
    b2 = [ 0.3; -0.3; 0];
    b3 = [-0.3; -0.3; 0];
    b4 = [-0.3;  0.3; 0];

    m  = 0.250;
    M  = 20.7;
    Mt = M + 4*m;

    %% KF
    Qkf = diag([100 100 10000 10000 100]);
    Rkf = diag([10 10 10 10 10]);
    Ckf = eye(5);
    P0  = 1e4 * eye(5);

    %% Motor / IO
    motorPause = 0.12;
    encPause   = 0.05;
    acc        = app.AccSpinner.Value;
    spd        = app.SpeedSpinner.Value;

    %% Logging
    cap    = 500;
    growBy = 200;

    t        = zeros(1,cap);
    tAll     = zeros(1,cap);
    Ymeas    = zeros(5,cap);
    Y_IMU    = zeros(6,cap);
    X_est    = zeros(5,cap);
    e        = zeros(2,cap);
    e_int    = zeros(2,cap);
    d_meas   = zeros(4,cap);
    d_cmd    = zeros(4,cap);
    CMm      = zeros(3,cap);
    motorErr = zeros(4,cap);
    motorRPM = zeros(4,cap);
    % u_cmd = zeros(4,cap);

    %% Initial encoder read
    d0 = zeros(4,1);
    fprintf('reading initial positions... ');
    for i = 1:4
        app.mksRunRelAxis(i, -0.001, 50, 128); pause(motorPause);
    end
    while any(d0 < 0.01)
        for i = 1:4
            d0(i) = app.ReadEncoder(i);
            % d0(i) = app.AbsoluteDisSpinner.Value/100;
            pause(0.25);
        end
    end
    % d0 = app.AbsoluteDisSpinner.Value/100.*ones(4,1);
    fprintf('\done');
    disp(d0)
    pause(5)

    if app.XYPreCheckbox.Value
        ModelInit_PostBalance(d0)
    else
        % ModelInit(app,d0);
        ModelInit_ZOH_10(app,d0)
    end
    ctrl = load('Ctrl_MPC_10.mat');
    disp('Model Successfully Initialized')

    %% Bounds / LQI settings
    d_min  = 0.001 * ones(4,1);
    d_max  = 0.495 * ones(4,1);
    du_max = ctrl.du_max * ones(4,1);     % max change in absolute command per MPC step
    keepZ  = 1;
    % plantT = ctrl.Ts;

    d_meas(:,1) = saturateVec(d0, d_min, d_max);
    d_cmd(:,1)  = d_meas(:,1);

    d_init = d_meas(:,1);
    %% Initial state
    X_est(:,1) = zeros(5,1);
    e_int(:,1) = zeros(2,1);
    t(1)       = 0;

    %% Plot
    app.plotsetup;
    updateEvery = 1;

    %% Tracking gate
    % If actual positions are still far from previous command, do not issue a new one.
    d_track_tol = ctrl.d_track_tol;   % 2 mm

    % The augmented model uses the state order
    %   x10 = [phi; theta; p; q; xi_phi; xi_theta; d1; d2; d3; d4].
    % Split the infinite-horizon gain so the online law is explicitly
    %   u = -Kx*x - Ki*xi,
    % where x = [phi; theta; p; q; d1; d2; d3; d4].
    [Kx, Ki, lqiPoles] = buildLQI10Gain(ctrl);
    fprintf('LQI closed-loop spectral radius: %.6f\n', max(abs(lqiPoles)));
    % Keep this true until one valid LQI command has been applied.  It is
    % re-armed whenever the controller is switched off or retuned.
    bumplessPending = true;

    fprintf("Running...\n");
    

    j = 2;
    while true
        if j > cap-1
            grow(cap + growBy);
        end

        app.CycleEditField.Value  = j;
        app.StatusEditField.Value = 'Running...';

        if app.StopRequestForAutoBalanceSwitch.Value == "Cancle"
            app.StatusEditField.Value = 'Stopped';
            break
        end

        tiLoop = tic;

        %% Read encoders
        for axis = 1:4
            d_meas(axis,j) = app.ReadEncoder(axis);
            if ~isfinite(d_meas(axis,j))
                d_meas(axis,j) = d_meas(axis,j-1);
                % d_meas(axis,j) = app.AbsoluteDisSpinner.Value / 100;
            end
            pause(encPause);
        end
        d_meas(:,j) = saturateVec(d_meas(:,j), d_min, d_max);
        app.AverageEditField.Value = mean(d_meas(:,j))*100;

        %% Read IMU
        flush(app.SerialPortCon);
        [~, gyro_dps, angle_deg, ~] = readHWT9053(app);
        pause(0.05);

        r  = deg2rad(angle_deg(1));
        p  = deg2rad(angle_deg(2));
        y  = deg2rad(angle_deg(3));
        wx = deg2rad(gyro_dps(1));
        wy = deg2rad(gyro_dps(2));
        wz = deg2rad(gyro_dps(3));

        if ~all(isfinite([r p y]))
            r = X_est(1,j-1);
            p = X_est(2,j-1);
            y = 0;
        end

        if ~all(isfinite([wx wy wz]))
            wx = X_est(3,j-1);
            wy = X_est(4,j-1);
            wz = X_est(5,j-1);
        end

        Ymeas(:,j) = [r; p; wx; wy; wz];
        Y_IMU(:,j) = [r; p; y; wx; wy; wz];

        %% CoM from measured masses
        CMm(:,j) = ( ...
            m*(b1 + c1*(d_meas(1,j)-0.2)) + ...
            m*(b2 + c2*(d_meas(2,j)-0.2)) + ...
            m*(b3 + c3*(d_meas(3,j)-0.2)) + ...
            m*(b4 + c4*(d_meas(4,j)-0.2)) ) / Mt;

        %% KF on 5-state attitude model
        % if j == 2
        %     [x_pred, P_pred] = app.KFpredict(X_est(:,j-1), P0, ctrl.Ad_op(1:5,1:5), Qkf);
        % else
        %     [x_pred, P_pred] = app.KFpredict(X_est(:,j-1), P_KF, ctrl.Ad_op(1:5,1:5), Qkf);
        % end
        % [X_est(:,j), P_KF] = app.KFupdate(x_pred, P_pred, Ymeas(:,j), Ckf, Rkf);

        %% KF on 5-state attitude model with output guard
        if j == 2
            P_prev = P0;
        else
            P_prev = P_KF;
        end
        
        [x_pred, P_pred] = app.KFpredict( ...
            X_est(:,j-1), P_prev, ctrl.Ad_op(1:5,1:5), Qkf);
        
        [x_kf, P_kf_new] = app.KFupdate( ...
            x_pred, P_pred, Ymeas(:,j), Ckf, Rkf);
        
        badKF = false;
        
        % เช็ค NaN / Inf ใน state
        if any(~isfinite(x_kf))
            badKF = true;
        end
        
        % เช็ค roll/pitch พุ่งเกิน limit
        if ~badKF
            if any(abs(rad2deg(x_kf(1:2))) > 50)
                badKF = true;
            end
        end
        
        % เช็ค state กระโดดแรงเกินไป
        if ~badKF && j > 2
            dXangDeg = abs(rad2deg(x_kf(1:2) - X_est(1:2,j-1)));
        
            if any(dXangDeg > 2*10)
                badKF = true;
            end
        end
        
        if badKF
            % ถ้า IMU sample เสีย หรือ KF update แล้วพุ่ง ให้ใช้ state ก่อนหน้า
            X_est(:,j) = X_est(:,j-1);
            P_KF = P_prev;
        
            fprintf("Bad KF/IMU at j=%d. Hold previous X_est.\n", j);
        else
            X_est(:,j) = x_kf;
            P_KF = P_kf_new;
        end

        % app.RollEditField_3.Value  = rad2deg(X_est(1,j));
        % app.PitchEditField_3.Value = rad2deg(X_est(2,j));

        %% Reference and integral error
        ref = [deg2rad(app.RollSpinner.Value); deg2rad(app.PitchSpinner.Value)];
        e(:,j) = X_est(1:2,j)-ref;
        
        %% Ten-state LQI (same model, measurements, gates, and limits as MPC)
        gainWasUpdated = false;
        if app.newTuning
            if app.XYPreCheckbox.Value
                ModelInit_PostBalance(d0)
            else
                ModelInit_ZOH_10(app,d0);
            end
            ctrl = load('Ctrl_MPC_10.mat');
            [Kx, Ki, lqiPoles] = buildLQI10Gain(ctrl);
            fprintf('LQI closed-loop spectral radius: %.6f\n', max(abs(lqiPoles)));
            disp('Control Parameters Updated')
            app.newTuning = 0;
            gainWasUpdated = true;
            bumplessPending = true;
        end

        controllerIsOn = app.ControllerSwitch.Value == "On";
        if ~controllerIsOn
            u_cmd = d_cmd(:,j-1);
            info.exitflag = 0;
            info.Xpred = [];
            bumplessPending = true;
        else
            % 10-state order shared with MainMPC_10_2:
            % [attitude(4); integral error(2); measured mass positions(4)]
            x10 = [X_est(1:4,j); e_int(:,j); d_meas(:,j)];
            x_lqi = x10([1:4 7:10]);

            if bumplessPending || gainWasUpdated
                % Choose xi so that the first constrained LQI command is as
                % close as possible to the command already being held.  The
                % common-mode component is omitted when keepZ is active,
                % because projectBoxSum restores that component exactly.
                e_int(:,j) = bumplessIntegral(Kx, Ki, x_lqi, ...
                    d_cmd(:,j-1), e_int(:,j), keepZ);
            end

            % d_err = d_meas(:,j) - (d_meas(:,j-1) +d_cmd(:,j-1));
            d_err = d_meas(:,j) - d_cmd(:,j-1);

            % If actuator still far from previous command, hold command
            if any(d_err > d_track_tol)
                u_cmd = d_cmd(:,j-1);
                info.exitflag = -99;
                info.Xpred = [];
                e_int(:,j) = e_int(:,j-1);
            else
                % Unconstrained LQI command in the same physical motor-axis
                % order as Bd_op.  No torque allocation or axis remapping.
                e_int(:,j) = e_int(:,j-1) + plantT * e(:,j);
                u_lqi = -Kx*x_lqi - Ki*e_int(:,j);

                if any(~isfinite(u_lqi))
                    u_cmd = d_cmd(:,j-1);
                    info.exitflag = -98;
                else
                    % Apply the same absolute-position and per-step slew
                    % limits used by MPC.
                    d_step_min = max(d_min, d_cmd(:,j-1)-du_max);
                    d_step_max = min(d_max, d_cmd(:,j-1)+du_max);

                    if keepZ
                        % Closest feasible command while preserving the
                        % initial total mass distribution exactly.
                        u_cmd = projectBoxSum(u_lqi, d_step_min, ...
                            d_step_max, sum(d_init));
                    else
                        u_cmd = saturateVec(u_lqi, d_step_min, d_step_max);
                    end
                    info.exitflag = 1;
                    if bumplessPending || gainWasUpdated
                        fprintf(['Bumpless LQI transfer applied; command ' ...
                            'change = %.6f m.\n'], ...
                            norm(u_cmd-d_cmd(:,j-1),inf));
                    end
                    bumplessPending = false;
                end
                info.Xpred = [];
            end
        end
        
        % tpred = [t(j), t(j) + (1:ctrl.N_mpc)*plantT];
        % d_cmd(:,j) = saturateVec(u_cmd, d_min, d_max);
        d_cmd(:,j) = saturateVec(u_cmd, d_min, d_max);

        %% Send command
        if app.ControllerSwitch.Value == "On"
            if 0
                % moveRel = d_cmd(:,j) - d_meas(:,j);

                app.mksRunRelAxis(1, d_cmd(1,j), spd, acc); pause(motorPause);
                app.mksRunRelAxis(2, d_cmd(2,j), spd, acc); pause(motorPause);
                app.mksRunRelAxis(3, d_cmd(3,j), spd, acc); pause(motorPause);
                app.mksRunRelAxis(4, d_cmd(4,j), spd, acc); pause(motorPause);
            else
                app.mksRunAbsAxis(1, d_cmd(1,j), spd, acc); pause(motorPause);
                % app.mksRunRelAxis(1, d_cmd(1,j)-d_meas(1,j), spd, acc); pause(motorPause);
                app.mksRunAbsAxis(2, d_cmd(2,j), spd, acc); pause(motorPause);
                % app.mksRunRelAxis(2, d_cmd(2,j)-d_meas(2,j), spd, acc); pause(motorPause);
                app.mksRunAbsAxis(3, d_cmd(3,j), spd, acc); pause(motorPause);
                app.mksRunAbsAxis(4, d_cmd(4,j), spd, acc); pause(motorPause);
                % app.mksRunRelAxis(1, u_cmd(1), spd, acc); pause(motorPause);
                % app.mksRunRelAxis(2, u_cmd(2), spd, acc); pause(motorPause);
                % app.mksRunRelAxis(3, u_cmd(3), spd, acc); pause(motorPause);
                % app.mksRunRelAxis(4, u_cmd(4), spd, acc); pause(motorPause);
            end
        end

        %% Motor diagnostics
        % for axis = 1:4
        %     motorErr(axis,j) = app.ReadError(axis);
        %     pause(motorPause);
        %     motorRPM(axis,j) = app.ReadRPM(axis);
        %     pause(motorPause);
        % end

        %% Timing
        tAll(j) = toc(tiLoop);
        tleft = plantT - tAll(j)
        if tleft > 0
            pause(tleft);
            tAll(j) = plantT;
        end
        t(j) = t(j-1) + tAll(j);
        
        % Np = size(info.Xpred,2);
        % rollPredPlot  = [X_est(1,j), info.Xpred(1,:)];
        % pitchPredPlot = [X_est(2,j), info.Xpred(2,:)];
        % tpred = [t(j), t(j) + (1:Np)*plantT];

        %% UI / print
        fprintf('Norm inf d_error: %.4f\n', norm(d_meas(:,j)-d_cmd(:,j-1), inf));
        fprintf('Angles [deg]: %.2f %.2f %.2f\n', angle_deg(1), angle_deg(2), angle_deg(3));
        fprintf('Integral Errors: %.4f %.4f\n', e_int(1,j), e_int(2,j));
        fprintf('Rates [dps]: %.2f %.2f %.2f\n', gyro_dps(1), gyro_dps(2), gyro_dps(3));
        fprintf('LQI u_cmd [m]: %.6f %.6f %.6f %.6f (status=%d)\n', ...
            d_cmd(1,j), d_cmd(2,j), d_cmd(3,j), d_cmd(4,j), info.exitflag);
        fprintf('d_meas [cm]: %.3f %.3f %.3f %.3f\n', ...
            100*d_meas(1,j), 100*d_meas(2,j), 100*d_meas(3,j), 100*d_meas(4,j));
        fprintf('d_cmd  [cm]: %.3f %.3f %.3f %.3f\n\n', ...
            100*d_cmd(1,j), 100*d_cmd(2,j), 100*d_cmd(3,j), 100*d_cmd(4,j));

        app.RollEditField_2.Value  = rad2deg(e(1,j));
        app.PitchEditField_2.Value = rad2deg(e(2,j));

        app.M1EditField.Value = 100*d_meas(1,j);
        app.M2EditField.Value = 100*d_meas(2,j);
        app.M3EditField.Value = 100*d_meas(3,j);
        app.M4EditField.Value = 100*d_meas(4,j);

        app.M1EditField_3.Value = motorErr(1,j);
        app.M2EditField_3.Value = motorErr(2,j);
        app.M3EditField_3.Value = motorErr(3,j);
        app.M4EditField_3.Value = motorErr(4,j);

        app.M1EditField_4.Value = motorRPM(1,j);
        app.M2EditField_4.Value = motorRPM(2,j);
        app.M3EditField_4.Value = motorRPM(3,j);
        app.M4EditField_4.Value = motorRPM(4,j);

        %% Plot
        if mod(j, updateEvery) == 0
            set(app.hRollEst,  'XData', t(2:j), 'YData', rad2deg(X_est(1,2:j)));
            set(app.hPitchEst, 'XData', t(2:j), 'YData', rad2deg(X_est(2,2:j)));
        
            if isfield(info,'Xpred') && ~isempty(info.Xpred)
                Np = size(info.Xpred,2);
        
                % start from current state/time
                tpred = [t(j), t(j) + (1:Np).*plantT];
                rollPredPlot  = [X_est(1,j), info.Xpred(1,1:Np)];
                pitchPredPlot = [X_est(2,j), info.Xpred(2,1:Np)];
        
                set(app.hRollPred,  'XData', tpred, 'YData', rad2deg(rollPredPlot));
                set(app.hPitchPred, 'XData', tpred, 'YData', rad2deg(pitchPredPlot));
        
                set(app.AngleAxes, 'XLim', [t(j)-60, t(j)+Np*plantT+1]);
            else
                set(app.hRollPred,  'XData', nan, 'YData', nan);
                set(app.hPitchPred, 'XData', nan, 'YData', nan);
                set(app.AngleAxes, 'XLim', [t(j)-60, t(j)+3]);
            end
        
            drawnow limitrate;
        
            set(app.hD1, 'XData', t(2:j), 'YData', 100*d_meas(1,2:j));
            set(app.hD2, 'XData', t(2:j), 'YData', 100*d_meas(2,2:j));
            set(app.hD3, 'XData', t(2:j), 'YData', 100*d_meas(3,2:j));
            set(app.hD4, 'XData', t(2:j), 'YData', 100*d_meas(4,2:j));
        
            set(app.hCMmX, 'XData', t(2:j), 'YData', 100*CMm(1,2:j));
            set(app.hCMmY, 'XData', t(2:j), 'YData', 100*CMm(2,2:j));
            set(app.hCMmZ, 'XData', t(2:j), 'YData', 100*CMm(3,2:j));
        
            drawnow;
        end

        j = j + 1;
        
    end

    %% Trim logs
    Jlast   = j - 1;
    Ymeas   = Ymeas(:,1:Jlast);
    Y_IMU   = Y_IMU(:,1:Jlast);
    X_est   = X_est(:,1:Jlast);
    e       = e(:,1:Jlast);
    e_int   = e_int(:,1:Jlast);
    d_meas  = d_meas(:,1:Jlast);
    d_cmd   = d_cmd(:,1:Jlast);
    CMm     = CMm(:,1:Jlast);
    t       = t(1:Jlast);
    
    savedPath = 'C:\Users\Kanatip\OneDrive - NARIT\MATLAB\AutoMass\SystemTest\Results\';
    ts = char(datetime('now','Format','yyyy-MM-dd_HHmmss'));
    
    presetXY = d_meas(:,max(1,Jlast-1));
    
    userSays = questdlg('Do you want to save the result?', 'SavePreset', 'Yes', 'No', 'No');
    if strcmp(userSays, 'Yes')
    
        % Ask user for note to append to filename
        answer = inputdlg('Enter note for file name:', 'Save Note', [1 50], {''});
        
        if isempty(answer)
            noteStr = '';
        else
            noteStr = strtrim(answer{1});
            % Replace invalid filename characters with underscore
            noteStr = regexprep(noteStr, '[<>:"/\\|?* ]', '_');
        end
    
        % Build file name
        if isempty(noteStr)
            savedName = fullfile(savedPath, ['Results_XY_LQI10_' ts '.mat']);
        else
            savedName = fullfile(savedPath, ['Results_XY_LQI10_' ts '_' noteStr '.mat']);
        end
    
        save('PresetXY.mat', 'presetXY');
        save(savedName, 't', 'X_est', 'Ymeas', 'Y_IMU', 'e', 'e_int', ...
            'd_meas', 'd_cmd', 'CMm', 'ctrl', 'Kx', 'Ki', 'lqiPoles', ...
            'spd', 'acc');
        
        disp(['Result is saved: ' savedName]);
    end

    function grow(newCap)
        add = newCap - cap;
        if add <= 0, return; end

        t(end+add)          = 0;
        tAll(end+add)       = 0;
        Ymeas(:,end+add)    = 0;
        Y_IMU(:,end+add)    = 0;
        X_est(:,end+add)    = 0;
        e(:,end+add)        = 0;
        e_int(:,end+add)    = 0;
        d_meas(:,end+add)   = 0;
        d_cmd(:,end+add)    = 0;
        CMm(:,end+add)      = 0;
        motorErr(:,end+add) = 0;
        motorRPM(:,end+add) = 0;

        cap = newCap;
    end

    function y = saturateVec(x, xmin, xmax)
        y = min(max(x, xmin), xmax);
    end

    function [KxOut, KiOut, poles] = buildLQI10Gain(controller)
        assert(isequal(size(controller.Ad_op),[10 10]), ...
            'LQI10 requires ctrl.Ad_op of size 10x10.');
        assert(isequal(size(controller.Bd_op),[10 4]), ...
            'LQI10 requires ctrl.Bd_op of size 10x4.');
        assert(isequal(size(controller.Q10),[10 10]), ...
            'LQI10 requires ctrl.Q10 of size 10x10.');
        assert(isequal(size(controller.R_MPC),[4 4]), ...
            'LQI10 requires ctrl.R_MPC of size 4x4.');

        % Infinite-horizon gain for precisely the augmented discrete model
        % and Q/R matrices loaded by MainMPC_10_2.
        [Kaug,~,poles] = dlqr(controller.Ad_op, controller.Bd_op, ...
            controller.Q10, controller.R_MPC);

        % Kaug*x10 = KxOut*[attitude; masses] + KiOut*integrals.
        KxOut = Kaug(:,[1:4 7:10]);
        KiOut = Kaug(:,5:6);
    end

    function xiBump = bumplessIntegral(KxIn, KiIn, xPlant, ...
            dHeld, xiPrevious, preserveSum)
        % Match the previously held motor command by adjusting only the two
        % integral states.  Starting from xiPrevious gives the minimum
        % correction if the matching equations are rank deficient.
        if preserveSum
            Pdiff = eye(4)-0.25*ones(4);
        else
            Pdiff = eye(4);
        end

        A_bump = Pdiff*KiIn;
        b_bump = -Pdiff*(dHeld + KxIn*xPlant);
        xiCandidate = xiPrevious + pinv(A_bump) * ...
            (b_bump-A_bump*xiPrevious);

        if all(isfinite(xiCandidate))
            xiBump = xiCandidate;
        else
            warning('Bumpless initialization failed; previous xi retained.');
            xiBump = xiPrevious;
        end
    end

    function dProj = projectBoxSum(dRaw, lb, ub, targetSum)
        % Euclidean projection onto lb <= d <= ub and sum(d)=targetSum.
        tol = 1e-12;
        if targetSum < sum(lb)-tol || targetSum > sum(ub)+tol
            error(['Mass-sum equality is infeasible with the current ' ...
                'position/slew limits.']);
        end

        lambdaLo = min(dRaw-ub)-1;
        lambdaHi = max(dRaw-lb)+1;
        for k = 1:80
            lambda = 0.5*(lambdaLo+lambdaHi);
            dTry = min(max(dRaw-lambda,lb),ub);
            if sum(dTry) > targetSum
                lambdaLo = lambda;
            else
                lambdaHi = lambda;
            end
        end
        dProj = min(max(dRaw-0.5*(lambdaLo+lambdaHi),lb),ub);
    end
end
