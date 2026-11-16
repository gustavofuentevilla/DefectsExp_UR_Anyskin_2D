close all
clear
% clearvars -except UR_N100_v2
clc

% CasADi 
% import casadi.*

%% Import

planner = 100;
% n_def = 0;
for run_idx = 1:1

filename = "/home/gustavo-fuentevilla/WS/DefectsExp_UR/MATLAB_ws/" + ...
           "Results2/N" + planner + "/"...
            + 0 + "Def/output_" + run_idx + ".mat";
load(filename)

tmp = n_iter;

%% Init

Par_PDF.flag_ExplorationStage = true;
phi_k_act = phi_k_REG(:,:,1);
Phi_hat_x_act = Phi_hat_x_reg(:,:,1);
Par_PDF.NoDataIterCounter = 0;
Par_PDF.flag_ExplorationStage = true;
Par_PDF.Prev_Data = [];
Par_PDF.Prev_numComponents = [];
Par_PDF.Prev_Mu_found = [0, 0];
Par_PDF.Prev_Sigma_found = [0, 0; 0, 0];
Par_PDF.D_KL_bar_u = [];
Par_PDF.D_max = 10;
n_iter = n_iter_max;

%% Loop

for i = 1:tmp

% Leer datos obtenidos

% Función para Leer los Datos (con la matriz de datos de salida)
folderPathBag = "/home/gustavo-fuentevilla/WS/DefectsExp_UR/Tests2/" + ...
                "N" + planner + "/" + 0 + "Def/Test" + run_idx + ...
                "/synced_data_" + i + ".csv";

full_data = csvReading(folderPathBag);

% Preprocessing step
% Data = [X_e_act, sensorSignal]
planned_vel = [t, X_e_dot_reg(:,:,i)];
[Data_current, Preprocess_struct(i)] = Preprocessing(full_data,...
                                            Thresholds,...
                                            planned_vel);

% DatosRegistro = [t, xee, yee, zee, signal, clean_signal]
Data_t_Xe_V = [full_data, Preprocess_struct(i).clean_signal];

% Plot Bag
% plotBag(Data_t_Xe_V, Thresholds, Preprocess_struct(i), X_e_reg(:,:,i),...
%         Par_PDF.flag_ExplorationStage)


% Registers
phi_k_REG(:,:,i) = phi_k_act;
Phi_hat_x_reg(:,:,i) = Phi_hat_x_act;

% PDF Estimation
Par_PDF.iteration = i;
Par_PDF.Prev_Phi_hat_x = Phi_hat_x_act;

t_pdf_init = tic;
[Phi_hat_x_next, Estim_sol{i}] = PDF_Estimator(Data_current, Par_PDF);
T_PDF_i(i) = toc(t_pdf_init);


% Update Iterations Counter where No data hav been found
Par_PDF.NoDataIterCounter = Par_PDF.NoDataIterCounter + Estim_sol{i}.flag_NoData;

if Par_PDF.NoDataIterCounter >= 2
    disp("No se registró ningún dato arriba del threshold en " + i + " iteraciones")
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
Par_PDF.Prev_Mu_found = cat(1, Par_PDF.Prev_Mu_found, Estim_sol{i}.Mu_found);
Par_PDF.Prev_Sigma_found = cat(3, Par_PDF.Prev_Sigma_found, Estim_sol{i}.Sigma_found);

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
phi_k_act = phi_k_reg;       % New target coefficients
Phi_hat_x_act = Phi_hat_x_next;

% Plot next PDF for debbuging
% figure;
% pcolor(x_1_grid, x_2_grid, ...
%        reshape(Phi_hat_x_next, length(x_2), length(x_1)),...
%        "FaceColor","interp","EdgeColor","none")
% xlim([L_1_l, L_1_u])
% ylim([L_2_l, L_2_u])
% title("Next PDF")
% xlabel('$x_1$ [m]')
% ylabel('$x_2$ [m]')
% axis equal tight
% grid on

end

%% Remove the initial value (zero values) for defects found
Mu_found = Par_PDF.Prev_Mu_found(2:end, :);
Sigma_found = Par_PDF.Prev_Sigma_found(:,:,2:end);

%% Save test

filename = "/home/gustavo-fuentevilla/WS/DefectsExp_UR/MATLAB_ws/" + ...
           "Results_new/N" + planner + "/"...
            + 0 + "Def/output_" + run_idx + ".mat";
save(filename)

end
% end

