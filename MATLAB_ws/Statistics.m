% Mean error distance between estimated and real defect locations
% Solo hay que cambiar el path (N100 o N150 / 1, 2 o 3 Def)

close all
clear
clc

% N100 = 10 sec; N150 = 15 sec; N200 = 20 sec
planner = "N200";

% Number of defects
def = 3;

% Number of tests per case
totalOut = 10;

% Buffers for:
nbIter = zeros(totalOut, 1);        % Number of iterations
nbMu = zeros(totalOut, 1);          % Number of found defects
T_traj = cell(totalOut, 1);         % Time spend computing ergodic trajectory
T_PDF = cell(totalOut, 1);          % Time spend computing the PDF
T_iter = cell(totalOut, 1);         % Times per iteration
Mu_buffer = cell(totalOut, 1);
Mu_found_buffer = cell(totalOut, 1);
Sigma_buffer = cell(totalOut, 1);
Sigma_found_buffer = cell(totalOut, 1);

dblCheck = zeros(totalOut, 1);

for out_i = 1:totalOut
    % Loading file and extract variables
    filename = "Results_new/" + planner + "/" + def +...
                "Def/output_" + out_i + ".mat";
    load(filename, "n_iter", "Mu_found", "Estim_sol", "r_s",...
         "T_ErgC_i", "T_PDF_i", "Mu", "Par_PDF", "Sigma", "Sigma_found")

    % Save data into a vector
    nbIter(out_i) = n_iter;
    nbMu(out_i) = height(Mu_found);

    % double check
    dblCheck(out_i) = Par_PDF.NoDataIterCounter;

    % Times
    T_traj{out_i} = T_ErgC_i;
    T_PDF{out_i} = T_PDF_i;
    T_iter{out_i} = T_ErgC_i + T_PDF_i;

    % Defect locations
    Mu_buffer{out_i} = Mu;
    Mu_found_buffer{out_i} = Mu_found;
    % Defect Covariances
    Sigma_buffer{out_i} = Sigma;
    Sigma_found_buffer{out_i} = Sigma_found;
end

%% Success rate (Number of tests in which all the defects are found)
successRate = sum(nbMu == def, 'all') / numel(nbMu) * 100;

% Success rate (porcentage of overall found defects)
% TotalFoundDef = 0;
% for X0_i = 1:totalX0
%     for out_i = 1:totalOut
%         TotalFoundDef = TotalFoundDef + height(Mu_found_buffer{X0_i, out_i});
%     end
% end
% 
% TotalDef = def*totalX0*totalOut;
%
% SR_def = TotalFoundDef/(TotalDef) * 100;

% SR Considering false positives
idx_fp = nbMu > def;
nbFalsePositives = zeros(size(nbMu));
nbFalsePositives(idx_fp) = nbMu(idx_fp) - def;
nbTotalFoundDef = nbMu;
nbTotalFoundDef(idx_fp) = def; 

TotalDef = def*totalOut;
TotalFoundDef = sum(nbTotalFoundDef, "all");
FalsePositives = sum(nbFalsePositives, "all");

SR_def = TotalFoundDef / (TotalDef + FalsePositives) * 100;

% Calculate the average values and standard deviations of iterations
avgIter = mean(nbIter, "all");
stdIter = std(nbIter, 0, "all");

% Time per iteration
TimePerIter = [];
for out_i = 1:totalOut
    TimePerIter = [TimePerIter;
                   T_iter{out_i}(1:nbIter(out_i))];
end

avgTimePerIter = mean(TimePerIter);
stdTimePerIter = std(TimePerIter);

% Time to compute trajectory
TimeTraj = [];
for out_i = 1:totalOut
    TimeTraj = [TimeTraj;
                T_traj{out_i}(1:nbIter(out_i))];
end

avgTimeTraj = mean(TimeTraj);
stdTimeTraj = std(TimeTraj);

% Mean error distance between estimated and real defect locations
e_centers = [];
for out_i = 1:totalOut
    % If found defects buffer its not empty
    if ~isempty(Mu_found_buffer{out_i})
        k_idx = dsearchn(Mu_buffer{out_i},...
                         Mu_found_buffer{out_i});
        Mu_tmp = Mu_buffer{out_i}(k_idx, :);
        e_centers = [e_centers;...
                     sum((Mu_tmp - Mu_found_buffer{out_i}).^2, 2).^0.5];
    end
end

avgLocationError = mean(e_centers);
stdLocationError = std(e_centers);

%% Shape metrics

EllipseIoU = [];
OrientationError = [];

for out_i = 1:totalOut
    % If found defects buffer its not empty
    if ~isempty(Mu_found_buffer{out_i})
        k_idx = dsearchn(Mu_buffer{out_i},...
                         Mu_found_buffer{out_i});
        Mu_tmp = Mu_buffer{out_i}(k_idx, :);
        Sigma_tmp = Sigma_buffer{out_i}(:,:,k_idx);
        % Mu_tmp matches with current Mu_found_buffer{out_i}
        % Sigma_tmp matches with current Sigma_found_buffer{out_i}
        Sigma_found_tmp = Sigma_found_buffer{out_i}; % With uncertainty
        % Erase geometric uncertainty to compute metric
        Sigma_found_tmp = ReadjustSigma(Sigma_found_tmp, -r_s, false);

        % Compute vector of Ellipse IoU metric on found defects
        EllipseIoU_current = getEllipseIoU(...
                                    Mu_tmp,...
                                    Sigma_tmp,...
                                    Mu_found_buffer{out_i},...
                                    Sigma_found_tmp,...
                                    100);
        EllipseIoU = [EllipseIoU;...
                      EllipseIoU_current];

        % Compute vector of Major axis orientation errors on found
        % defects
        OrientationErrorCurrent = getOrientationError(...
                                    Sigma_tmp,...
                                    Sigma_found_buffer{out_i});
        OrientationError = [OrientationError; OrientationErrorCurrent];

    end
    
end

% Mean and standard deviations
avgEIoU = mean(EllipseIoU);
stdEIoU = std(EllipseIoU);

avgOrientationError = mean(OrientationError);
stdOrientationError = std(OrientationError);


