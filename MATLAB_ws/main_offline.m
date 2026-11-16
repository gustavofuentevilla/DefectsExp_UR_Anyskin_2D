close all
% clear
clearvars -except UR_N200_v2
clc

% CasADi 
import casadi.*

% loading casadi function object (comment if it's already loaded)
% UR_N100_v2 = Function.load('CasADi_Formulation/UR_N100_v2.casadi');

%% Initializations

Initializations

% Times
T_ErgC_i = zeros(n_iter_max, 1);
T_PDF_i = zeros(n_iter_max, 1);

%% Offline Loop

% Iteration 
i = 1;
    % Ergodic solution
    t_erg_init = tic;
    [Z, U] = UR_N200_v2(z_act, phi_k_act); 
    T_ErgC_i(i) = toc(t_erg_init);
    Z = full(Z)';
    U = full(U)';

    % Desired Ergodic Trajectory X_e_d(t) = [x_1, x_2]
    X_e_d = [Z(:, 1), Z(:, 3)];
    X_e_d_dot = [Z(:, 2), Z(:, 4)];

    % Spline: Adding points to the desired trajectory
    x_1e_d_spline = spline(t, X_e_d(:,1), t_spline);
    x_2e_d_spline = spline(t, X_e_d(:,2), t_spline);
    X_e_d_spline = [x_1e_d_spline, x_2e_d_spline];
    
    % Spline to velocities and accelerations (Not really used)
    x_1e_dot_spline = spline(t, X_e_d_dot(:,1), t_spline);
    x_2e_dot_spline = spline(t, X_e_d_dot(:,2), t_spline);
    X_e_dot_spline = [x_1e_dot_spline, x_2e_dot_spline];

    u_1_spline = spline(t(1:end-1), U(:,1), t_spline(1:end-1));
    u_2_spline = spline(t(1:end-1), U(:,2), t_spline(1:end-1));
    u_spline = [u_1_spline, u_2_spline];
    
    % Save trajectory into a csv file
    ErgodicTraj = [t_spline, X_e_d_spline];
    T = array2table(ErgodicTraj, 'VariableNames', {'Tiempo', 'x_ee', 'y_ee'});
    archivo = "/home/gustavo-fuentevilla/WS/DefectsExp_UR/Tests_NonG/" + ...
                "Test/trayectoria_" + i + ".csv";
    writetable(T, archivo)

    %% Execute the robot motion by this point %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    %
    % ros2 launch easy_ur_control easy_ur_launcher.launch.py robot_ip:=192.168.100.10 ur_type:=ur3e ctrl:=cartesian_compliance_controller;
    % ros2 launch ur_motion_routines ur_motion_routines.launch.py i:=1;
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    
    %% Read the data

    folderPathBag = fullfile("/home", "gustavo-fuentevilla",...
                    "WS","DefectsExp_UR", "Tests_NonG", "Test",...
                    "synced_data_" + i + ".csv");
    full_data = csvReading(folderPathBag);

    % Pre-process the data 
    % Data structure = [Position, sensorSignal]
    planned_vel = [t, X_e_d_dot];
    [Data_current, Preprocess_struct(i)] = Preprocessing(full_data,...
                                                Thresholds,...
                                                planned_vel);
    
    % DataRegister = [t, xee, yee, zee, signal, clean_signal]
    Data_t_Xe_V = [full_data, Preprocess_struct(i).clean_signal];

    % Plot (for debugging)
    plotBag(Data_t_Xe_V, Thresholds, Preprocess_struct(i), X_e_d,...
            Par_PDF.flag_ExplorationStage)

    %% Registers
    z_reg(:,:,i) = Z;
    u_reg(:,:,i) = U;
    X_e_reg(:,:,i) = X_e_d;
    X_e_dot_reg(:,:,i) = X_e_d_dot;
    phi_k_REG(:,:,i) = phi_k_reg;
    Phi_hat_x_reg(:,:,i) = Phi_hat_x_act;
    X_e_spline_reg(:,:,i) = X_e_d_spline;
    X_e_dot_spline_reg(:,:,i) = X_e_dot_spline;
    u_spline_reg(:,:,i) = u_spline;
    Data_t_Xe_V_reg(1:size(Data_t_Xe_V,1),1:size(Data_t_Xe_V,2),...
                                                i) = Data_t_Xe_V;

    % PDF Estimation
    Par_PDF.iteration = i;
    Par_PDF.Prev_Phi_hat_x = Phi_hat_x_act;

    t_pdf_init = tic;
    [Phi_hat_x_next, Estim_sol{i}] = PDF_Estimator(Data_current, Par_PDF);
    T_PDF_i(i) = toc(t_pdf_init);

    % Update Iterations Counter when No useful data have been found
    Par_PDF.NoDataIterCounter = Par_PDF.NoDataIterCounter +...
                                Estim_sol{i}.flag_NoData;

    if Par_PDF.NoDataIterCounter >= 2
        disp("No data registered above the threshold in " + i +...
            " iterations")
        n_iter = i;
        % break;
    end

    % Save D_KL from first iteration to set the exploration function
    if (i == 1) || (i == 2 && Par_PDF.NoDataIterCounter == 1)
        Par_PDF.D_KL_bar_u = Estim_sol{i}.D_KL;
    end

    % Detect the falling edge of Exploration flag termination
    if i > 1
        falling_edge = (Estim_sol{i}.flag_ExplorationStage - ...
                        Estim_sol{i-1}.flag_ExplorationStage) == -1;
    else
        falling_edge = false;
    end
    % Save the Exploration flag (turned off) and the number of components 
    if falling_edge
        Par_PDF.flag_ExplorationStage = Estim_sol{i}.flag_ExplorationStage;
        Par_PDF.Prev_numComponents = Estim_sol{i}.numComponents;
    end

    % Save found defects if any
    Par_PDF.Prev_Mu_found = cat(1, Par_PDF.Prev_Mu_found,...
                                Estim_sol{i}.Mu_found);
    Par_PDF.Prev_Sigma_found = cat(3, Par_PDF.Prev_Sigma_found,...
                                   Estim_sol{i}.Sigma_found);

    if Estim_sol{i}.flag_done
        n_iter = i; % Save number of iterations achieved
        disp("Algoritmo terminado en " + i + " iteraciones")
        % break;
    end

    % Saving Data to use it as "Previous data" in next iterations
    Par_PDF.Prev_Data = Estim_sol{i}.Data;

    % Compute new Fourier coefficients for \hat{Phi}(x)
    [phi_k_reg, ~, ~] = FourierCoef_RefPDF(Phi_hat_x_next, Par_struct);

    % Update parameters for next iteration
    z_act = Z(end,:)';           % Initial condition for state
    phi_k_act = phi_k_reg;       % New target coefficients
    Phi_hat_x_act = Phi_hat_x_next;
    
    % Plot next PDF for debugging
    figure;
    pcolor(x_1_grid, x_2_grid, ...
           reshape(Phi_hat_x_next, length(x_2), length(x_1)),...
           "FaceColor","interp","EdgeColor","none")
    xlim([L_1_l, L_1_u])
    ylim([L_2_l, L_2_u])
    title("Next PDF")
    xlabel('$x_1$ [m]')
    ylabel('$x_2$ [m]')
    axis equal tight
    grid on


%% Remove the initial value (zero values) for defects found
Mu_found = Par_PDF.Prev_Mu_found(2:end, :);
Sigma_found = Par_PDF.Prev_Sigma_found(:,:,2:end);

% ------------ Save test
% save(sprintf("Results_NonG/output_.mat"),...
%      "-regexp", "^(?!(UR_N200_v2)$).");


