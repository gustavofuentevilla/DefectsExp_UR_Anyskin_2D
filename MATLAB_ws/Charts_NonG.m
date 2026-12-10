%% Charts

close all
clearvars -except UR_N200_v2
clc

% Load data
load("Results_NonG/output_9.mat")

%% Real data extraction

t_real_reg = cell(1, n_iter);
X_e_real_reg = cell(1, n_iter);
V_real_reg = cell(1, n_iter);
T_s_real = zeros(1, n_iter);

for i = 1:n_iter
    % Extract real data
    t_real_reg{i} = Data_t_Xe_V_reg(:,1,i);
    X_e_real_reg{i} = Data_t_Xe_V_reg(:,2:3,i);
    V_real_reg{i} = Data_t_Xe_V_reg(:,end,i); % Clean signal

    idx_nan = isnan(t_real_reg{i});
    % Remove NaNs
    t_real_reg{i}(idx_nan) = [];
    X_e_real_reg{i}(idx_nan, :) = [];
    V_real_reg{i}(idx_nan) = [];
    
    % Compute sample time of every iteration
    T_s_real(i) = mean( diff( t_real_reg{i} ) );
end


%% Ergodic metric and empirical distribution reconstruction

Varepsilon_reg = zeros(length(t), 1, n_iter);
C_x_reg = zeros(height(Omega), length(t), n_iter);

for r = 1:n_iter
    c_k = zeros(K^n, 1);
    C_x = zeros(height(Omega), 1);
    for i = 1:length(t)

        % Compute Fourier Functions and coefficients on the new position
        f_k_traj = prod(cos( K_cal'.*pi.*(X_e_reg(i,:,r) - L_i_l)./...
                        (L_i_u - L_i_l) ), 2) ./ h_k_reg ;
        c_k = c_k + (f_k_traj*T_s)/(t_f) ;

        % Ergodic metric
        Varepsilon = sum( Lambda_k .* (c_k - phi_k_REG(:,:,r)).^2 );

        % Empirical distribution reconstruction
        C_x_i = zeros(height(Omega), 1);
        for j = 1:K^n
            C_x_i = C_x_i + c_k(j)*f_k_reg(:,j);
        end

        
        C_x = C_x + C_x_i;

        % Registers
        C_x_reg(:,i,r) = C_x;
        Varepsilon_reg(i,:,r) = Varepsilon;

    end

end

%  Ergodic metric and empirical distribution of real trajectories

Varepsilon_real_reg = cell(1, n_iter);
C_x_real_reg = cell(1, n_iter);

for r = 1:n_iter
    c_k_real = zeros(K^n, 1);
    C_x_real = zeros(height(Omega), 1);
    for i = 1:length(t_real_reg{r})

        % Compute Fourier Functions and coefficients on the real position
        f_k_real = prod(cos( K_cal'.*pi.*(X_e_real_reg{r}(i,:)-L_i_l)./...
                        (L_i_u - L_i_l) ), 2) ./ h_k_reg ;
        c_k_real = c_k_real + (f_k_real*T_s_real(r))/(t_f) ;

        % Ergodic metric
        Varepsilon_real = sum( Lambda_k .* (c_k_real -...
                               phi_k_REG(:,:,r)).^2 );

        % Empirical distribution reconstruction
        C_x_real_i = zeros(height(Omega), 1);
        for j = 1:K^n
            C_x_real_i = C_x_real_i + c_k_real(j)*f_k_reg(:,j);
        end

        C_x_real = C_x_real + C_x_real_i;

        % Registers
        C_x_real_reg{r}(:,i) = C_x_real;
        Varepsilon_real_reg{r}(i,:) = Varepsilon_real;

    end

end


%% Pre-Procesing for charts

% --------- Ideal data concatenation

t_total = zeros(n_iter*(length(t)-1) + 1, 1);
X_e_total = zeros(n_iter*(length(t)-1) + 1, 2);
X_e_dot_total = zeros(n_iter*(length(t)-1) + 1, 2);
Varepsilon_total = zeros(n_iter*(length(t)-1) + 1, 1);
u_total = zeros(n_iter*(length(t)-1) + 1, 2);

for i = 1:n_iter

    id_init = ((i - 1)*(length(t)-1) + 1);
    id_last = (i*(length(t)-1) + 1);       

    t_total( id_init:id_last ) = (i - 1)*t(end) + t;
    X_e_total( id_init:id_last, : ) = X_e_reg(:,:,i);
    X_e_dot_total( id_init:id_last, : ) = X_e_dot_reg(:,:,i);
    Varepsilon_total( id_init:id_last, : ) = Varepsilon_reg(:,:,i);
    u_total( id_init:id_last, : ) = [u_reg(:,:,i); [NaN, NaN]];

end

% --------- Real data concatenation

sizesData = zeros(1, n_iter);
for i = 1:n_iter
    sizesData(i) = size(t_real_reg{i}, 1);
end

t_real_total = t_real_reg{1};
X_e_real_total = X_e_real_reg{1};
V_real_total = V_real_reg{1};
Varepsilon_real_total = Varepsilon_real_reg{1};
for i = 2:n_iter
    t_real_total = cat(1, t_real_total, t_f*(i-1) + t_real_reg{i});
    X_e_real_total = cat(1, X_e_real_total, X_e_real_reg{i});
    V_real_total = cat(1, V_real_total, V_real_reg{i});
    Varepsilon_real_total = cat(1, Varepsilon_real_total,...
                                Varepsilon_real_reg{i});
end

%% Definitions


% Estimated distribution
GMM_hat = gmdistribution(Mu_found, Sigma_found);
Phi_hat_final = pdf(GMM_hat, Omega);
n_def_found = size(Sigma_found, 3);

% Estimated ellipses definition
nbDrawingSeg = 100;
tmp_vec = linspace(-pi, pi, nbDrawingSeg)';
stdev_Phi_hat = zeros(size(Sigma_found));
Sigma_ast_Phi_hat = zeros(size(Sigma_found));
Elipse_Phi_hat = zeros(height(tmp_vec), 2, n_def_found);
for j = 1:n_def_found
    stdev_Phi_hat(:,:,j) = sqrtm(Sigma_found(:,:,j));
    Sigma_ast_Phi_hat(:,:,j) = 3*stdev_Phi_hat(:,:,j);
    Elipse_Phi_hat(:,:,j) = [cos(tmp_vec), sin(tmp_vec)]* ...
                            real(Sigma_ast_Phi_hat(:,:,j)) +...
                            repmat(Mu_found(j,:), nbDrawingSeg, 1);
end

% For ellipses with no geometric uncertainty
Sigma_found_NoUnc = ReadjustSigma(Sigma_found, -r_s, false);
stdev_Phi_hat_NoUnc = zeros(size(Sigma_found));
Sigma_ast_Phi_hat_NoUnc = zeros(size(Sigma_found));
Elipse_Phi_hat_NoUnc = zeros(height(tmp_vec), 2, n_def_found);
for j = 1:n_def_found
    stdev_Phi_hat_NoUnc(:,:,j) = sqrtm(Sigma_found_NoUnc(:,:,j));
    Sigma_ast_Phi_hat_NoUnc(:,:,j) = 3*stdev_Phi_hat_NoUnc(:,:,j);
    Elipse_Phi_hat_NoUnc(:,:,j) = [cos(tmp_vec), sin(tmp_vec)]* ...
                            real(Sigma_ast_Phi_hat_NoUnc(:,:,j)) +...
                            repmat(Mu_found(j,:), nbDrawingSeg, 1);
end

% Ellipse definition of not found defects estimations
if ~Estim_sol{end}.flag_done 
    Sigma_not_found = Estim_sol{end}.GMModel.Sigma;
    Mu_not_found = Estim_sol{end}.GMModel.mu;
    n_def_not_found = size(Sigma_not_found, 3);

    stdev_notfound = zeros(size(Sigma_not_found));
    Sigma_ast_not_found = zeros(size(Sigma_not_found));
    Elipse_not_found = zeros(height(tmp_vec), 2, n_def_not_found);
    for j = 1:n_def_not_found
        stdev_notfound(:,:,j) = sqrtm(Sigma_not_found(:,:,j));
        Sigma_ast_not_found(:,:,j) = 3*stdev_notfound(:,:,j);
        Elipse_not_found(:,:,j) = [cos(tmp_vec), sin(tmp_vec)]* ...
                                real(Sigma_ast_not_found(:,:,j)) +...
                                repmat(Mu_not_found(j,:), nbDrawingSeg, 1);
    end
end

FoundDef_color = [0.8500 0.3250 0.0980];
NotFoundDef_color = [0.4660 0.6740 0.1880];
contornos = 25;

% Constraint values vs D_KL measure
iter_vec = (1:n_iter)';
variaciones = zeros(size(iter_vec));

for r = 1:n_iter
    if Estim_sol{r}.flag_NoData
        variaciones(r) = NaN;
    else
        variaciones(r) = Estim_sol{r}.MinVariation;
    end
end

D_KL_reg = zeros(1, n_iter);
for i = 1:n_iter
    if Estim_sol{i}.flag_NoData
        D_KL_reg(i) = NaN;
    else
        D_KL_reg(i) = Estim_sol{i}.D_KL;
    end
end

% Constraint function
D_KL_bar_u = Par_PDF.D_KL_bar_u;
if ~isempty(D_KL_bar_u)
D_KL_tmp = (0:0.01:D_KL_bar_u+2)';
Variation_thres_eps = Par_PDF.Thres_Variation - 0.001;

MaxVarCons = Par_PDF.MaxVarCons;

func = D_KL_tmp*MaxVarCons/D_KL_bar_u;

func(func <= Variation_thres_eps) = Variation_thres_eps;
func(func >= MaxVarCons) = MaxVarCons;
end

%% PLOTTING

fig1h = figure(1);
layout1h = tiledlayout(fig1h, 5, 1);

nexttile
plot(t_total, X_e_total, 'LineWidth', 2)
title("Position States")
xlabel('Time [s]')
ylabel('Position [m]')
legend('$x_1$', '$x_2$')
grid on

nexttile
plot(t_total, X_e_dot_total, 'LineWidth', 2)
title("Velocity States")
xlabel('Time [s]')
ylabel('Velocity [m/s]')
legend('$\dot{x}_1$', '$\dot{x}_2$')
grid on

nexttile
plot(t_total, sqrt(X_e_dot_total(:,1).^2 + X_e_dot_total(:,2).^2),...
    'LineWidth', 2)
title("Velocity Norm")
xlabel('Time [s]')
ylabel('Velocity [m/s]')
legend('$|v|$')
grid on

nexttile
plot(t_total, u_total, 'LineWidth', 2)
title("Control actions")
xlabel('Time [s]')
ylabel('Force [N]')
legend('$u_1$', '$u_2$')
grid on

nexttile
plot(t_total, Varepsilon_total, "LineWidth",2)
title("Ergodic Metric")
xlabel('Time [s]')
ylabel('$\varepsilon \left( \mathbf{X_e}(t), \Phi(\mathbf{x}) \right) $')
grid on

set(findall(fig1h,'-property','Interpreter'),'Interpreter','latex') 
set(findall(fig1h,'-property','TickLabelInterpreter'), ...
    'TickLabelInterpreter','latex')
set(findall(fig1h, "-property", "FontSize"), "FontSize", 18)

%% Real data plots

fig4h = figure(4);
subplot(3,1,1)
plot(t_real_total, V_real_total, 'LineWidth', 1.5)
title("Sensor measurements over time",'Interpreter','latex')
xlabel('Time [s]','Interpreter','latex')
ylabel('Magnetic Flux [$\mu~T$]','Interpreter','latex')
hold on
yline(thres_meas, "-", "$\Gamma_V$", "LineWidth", 2.5);
hold off
grid on
legend("$V(t)$", "Threshold")

subplot(3,1,2)
plot(t_real_total, X_e_real_total, 'LineWidth', 1.5)
title("Real Position States Measurements",'Interpreter','latex')
xlabel('Time [s]','Interpreter','latex')
ylabel('Position [m]','Interpreter','latex')
legend('$x_1$', '$x_2$','Interpreter','latex')
grid on

subplot(3,1,3)
plot(t_real_total, Varepsilon_real_total, "LineWidth",2)
title("Real Ergodic Metric")
xlabel('Time [s]')
ylabel('$\varepsilon \left( \mathbf{X_e}(t), \Phi(\mathbf{x}) \right) $')
grid on

set(findall(fig4h,'-property','Interpreter'),'Interpreter','latex') 
set(findall(fig4h,'-property','TickLabelInterpreter'), ...
    'TickLabelInterpreter','latex')
set(findall(fig4h, "-property", "FontSize"), "FontSize", 20)


%% Charts about the GMM training

columnas = 3;
if Estim_sol{n_iter}.flag_done
    limit_id = n_iter + 1;
    filas = ceil((n_iter + 1)/columnas);
else
    limit_id = n_iter;
    filas = ceil((n_iter)/columnas);
end

figure(21)
for i = 1:limit_id
    subplot(filas, columnas, i)
    surf(x_1_grid, x_2_grid, ...
        reshape(Phi_hat_x_reg(:,:,i), length(x_2), length(x_1)),...
        'EdgeColor','interp','FaceColor','interp')
    xlim([L_1_l, L_1_u])
    ylim([L_2_l, L_2_u])
    title("Estimated PDF: GMM, iteration " + i,'Interpreter','latex')
    xlabel('$x_1$ [m]','Interpreter','latex')
    ylabel('$x_2$ [m]','Interpreter','latex')
    grid on
    legend('$\hat{\Phi}(\mathbf{x})$',...
            'Interpreter','latex','Location','best')
end

columnas = 3;
filas = ceil((n_iter)/columnas);

for i = 1:n_iter
    figure(22)
    subplot(filas, columnas, i)
    if ~Estim_sol{i}.flag_NoData
    hist3(Estim_sol{i}.Data_Xe_hist_V(:,1:2),'CDataMode','auto', ...
        'FaceColor','interp',...
        "EdgeColor","none",'Nbins',[length(x_1)-1, length(x_2)-1])
    xlim([L_1_l, L_1_u])
    ylim([L_2_l, L_2_u])
    title("GMM fit, iteration " + i,'Interpreter','latex')
    legend("Training data",'Interpreter','latex', 'Location','best')
    xlabel('$x_1$ [m]','Interpreter','latex')
    ylabel('$x_2$ [m]','Interpreter','latex')
    zlabel('Measurement int','Interpreter','latex')
    grid on
    end

    figure(23)
    subplot(filas, columnas, i)
    scatter3(X_e_real_reg{i}(:,1), X_e_real_reg{i}(:,2), ...
            V_real_reg{i}, 10, V_real_reg{i},"filled")
    colorbar
    xlim([L_1_l, L_1_u])
    ylim([L_2_l, L_2_u])
    title("Measurements on spatial domain, iteration " + i, ...
          'Interpreter','latex')
    xlabel('$x_1$ [m]','Interpreter','latex')
    ylabel('$x_2$ [m]','Interpreter','latex')
    zlabel('$V_k$ [N]','Interpreter','latex')
    grid on
    constantplane("z",thres_meas,"FaceAlpha",1)
end

%% Minimum variation constraint

fig25h = figure(25);

yyaxis left
VarCons_plot = plot(iter_vec, variaciones, "b-o", ...
                    "LineWidth", 2, "MarkerSize", 10);
yline(Par_PDF.Thres_Variation, "k--", ...
    "Threshold for finding a defect = " + Par_PDF.Thres_Variation,...
    "LineWidth", 2, "LabelHorizontalAlignment","right")
xlabel('Iteration')
ylabel('Distance [m]')
xlim([1, n_iter])
xticks(iter_vec)
ytickformat('%.2f')
grid on
ax = gca;
ax.YColor = 'b';

yyaxis right
D_KL_plot = plot(iter_vec, D_KL_reg, "-o", ...
                "LineWidth", 2, "MarkerSize", 10);
ylabel("Information [nat]")
grid on

legend([VarCons_plot, D_KL_plot],...
       {"Minimum Variation Constraint", ...
       "$D_{KL}$ measure from Prior to Posterior PDF"})

set(findall(fig25h,'-property','Interpreter'),'Interpreter','latex') 
set(findall(fig25h,'-property','TickLabelInterpreter'), ...
    'TickLabelInterpreter','latex')
set(findall(fig25h, "-property", "FontSize"), "FontSize", 20)

% Constraint function

if ~isempty(D_KL_bar_u)
fig26h = figure(26);
plot(D_KL_tmp, func, "LineWidth", 2)
yline(Par_PDF.Thres_Variation, "-", ...
    "Variation threshold for finding a defect",...
    "LineWidth", 2)
xline(D_KL_bar_u, "-r", "$\bar{D}_{KL}$ = " + D_KL_bar_u, ...
     "LineWidth", 2, "LabelVerticalAlignment","middle")
title("Minimum variation constraint as a function of $KL$ divergence")
xlabel("Information [nat]")
ylabel("Distance [m]")
xtickformat('%.1f')
ytickformat('%.3f')
grid on

set(findall(fig26h,'-property','Interpreter'),'Interpreter','latex') 
set(findall(fig26h,'-property','TickLabelInterpreter'), ...
    'TickLabelInterpreter','latex')
set(findall(fig26h, "-property", "FontSize"), "FontSize", 20)
end

%% Results

FoundDef_color = hex2rgb("#238b45");
NotFoundDef_color = "yellow";
RealDef_color = "black";
Trayectory_color = hex2rgb("#d94801");

columnas = 5;
filas = ceil((n_iter + 1)/columnas);

x_1_tmp = (L_1_l:dx_1/4:L_1_u)';
x_2_tmp = (L_2_l:dx_2/4:L_2_u)';
[x_1_grid_tmp, x_2_grid_tmp] = meshgrid(x_1_tmp, x_2_tmp);
Omega_tmp = [reshape(x_1_grid_tmp,[],1), reshape(x_2_grid_tmp,[],1)];
def_1_tmp = rectangular_def(Omega_tmp, C_r_1, theta_r_1, rect_lens_1);
def_2_tmp = rectangular_def(Omega_tmp, C_r_2, theta_r_2, rect_lens_2);
def_3_tmp = rectangular_def(Omega_tmp, C_r_3, theta_r_3, rect_lens_3);
Phi_x_tmp = pi_1*def_1_tmp.pdf + pi_2*def_2_tmp.pdf + pi_3*def_3_tmp.pdf;

nivel = 0.1;
% Extract one level curve of defects for plotting
figure
cont_M = contour(x_1_grid_tmp, x_2_grid_tmp,...
                reshape(Phi_x_tmp, length(x_2_tmp), length(x_1_tmp)),...
                [nivel, nivel], "-.","LineWidth", 3,...
                "Color", RealDef_color);
close;
cont_M = cont_M';
idx_cont = find(cont_M(:,1) == nivel);
n_def_plot = length(idx_cont);
def_plot = cell(n_def_plot,1);
% Extract the sequence of points for every defect
for i = 1:n_def_plot
    pointsPerDef = cont_M(idx_cont(i), 2);
    def_plot{i} = cont_M(idx_cont(i)+1:idx_cont(i)+pointsPerDef, :);
end



columnas = 5;
filas = ceil((n_iter + 1)/columnas);

fig31h = figure(31);
layout31h = tiledlayout(fig31h, filas, columnas);
title(layout31h, "Evolution of real robot on space",...
    "interpreter", "latex", "FontSize", 30)

for i = 1:n_iter
    SigF_tmp(i).Sigma_found = Estim_sol{i}.Sigma_found;
    MuF_tmp(i).Mu_found = Estim_sol{i}.Mu_found;
end

for i = 1:n_iter

    nexttile(layout31h)

    probmap_ax = pcolor(x_1_grid, x_2_grid, ...
            reshape(Phi_hat_x_reg(:,:,i), length(x_2), length(x_1)),...
            "EdgeColor","none", "FaceColor","interp");
    title("Iteration " + i)
    xtickformat('%.2f')
    ytickformat('%.2f')
    xticks([L_1_l, L_1_u])
    yticks([L_2_l, L_2_u])
    axis equal tight
    xlim([L_1_l, L_1_u])
    ylim([L_2_l, L_2_u])
    grid on
    if i == n_iter
        c = colorbar;
        c.Ticks = [c.Limits(1), c.Limits(2)];
        c.TickLabels = {'0', '1'};
        % c.Label.String = "Probability";
    end
    hold on
    
    % Plot real non-Gaussian defects
    for j = 1:n_def_plot
        realdef_ax = plot(def_plot{j}(:,1), def_plot{j}(:,2),...
                          "-.", "LineWidth", 3, "Color", RealDef_color);
    end
    plot(Mu(:,1),Mu(:,2),'.','MarkerSize',15, "Color", RealDef_color)
    
% ----Plot already found defects in i-th iteration
    if i > 1
        nbDrawingSeg = 100;
        tmp_vec = linspace(-pi, pi, nbDrawingSeg)';
        Sigma_tmp = cat(3, SigF_tmp(1:i-1).Sigma_found);
        Mu_tmp = cat(1, MuF_tmp(1:i-1).Mu_found);
        if ~isempty(Sigma_tmp)
            stdev_tmp = zeros(size(Sigma_tmp));
            Sigma_ast_tmp = zeros(size(Sigma_tmp));
            Elipse_tmp = zeros(height(tmp_vec), 2, size(Sigma_tmp, 3));
            % No uncertainty Sigma
            Sigma_NoUnc_tmp = ReadjustSigma(Sigma_tmp, -r_s, false);
            stdevNoUnc_tmp = zeros(size(Sigma_NoUnc_tmp));
            SigmaNoUnc_ast_tmp = zeros(size(Sigma_NoUnc_tmp));
            ElipseNoUnc_tmp = zeros(height(tmp_vec), 2, size(Sigma_NoUnc_tmp, 3));
            for j = 1:size(Sigma_tmp, 3)
                stdev_tmp(:,:,j) = sqrtm(Sigma_tmp(:,:,j));
                Sigma_ast_tmp(:,:,j) = 3*stdev_tmp(:,:,j);
                Elipse_tmp(:,:,j) = [cos(tmp_vec), sin(tmp_vec)]* ...
                                        real(Sigma_ast_tmp(:,:,j)) +...
                                        repmat(Mu_tmp(j,:), nbDrawingSeg, 1);
                % No uncertainty Sigma
                stdevNoUnc_tmp(:,:,j) = sqrtm(Sigma_NoUnc_tmp(:,:,j));
                SigmaNoUnc_ast_tmp(:,:,j) = 3*stdevNoUnc_tmp(:,:,j);
                ElipseNoUnc_tmp(:,:,j) = [cos(tmp_vec), sin(tmp_vec)]* ...
                                        real(SigmaNoUnc_ast_tmp(:,:,j)) +...
                                        repmat(Mu_tmp(j,:), nbDrawingSeg, 1);
            end
            for j = 1:size(Sigma_tmp, 3)
                realdef_ax(j) = plot(Elipse_tmp(:,1,j), Elipse_tmp(:,2,j),...
                                    "-.", "LineWidth", 3,...
                                    "Color", FoundDef_color);
            end
            plot(Mu_tmp(:,1),Mu_tmp(:,2),'.',...
                'MarkerSize',15, "Color", FoundDef_color)
            for j = 1:size(Sigma_tmp, 3)
                F_def_ax(j) = patch(Elipse_tmp(:,1,j), Elipse_tmp(:,2,j),...
                                    FoundDef_color, 'LineWidth', 3,...
                                    'EdgeColor', FoundDef_color,...
                                    "FaceAlpha",0.2);
                % Plot no uncertain Ellipses
                plot(ElipseNoUnc_tmp(:,1,j), ElipseNoUnc_tmp(:,2,j),...
                                    "-.", "LineWidth", 3,...
                                    "Color", FoundDef_color);
            end
        end
    end

    % Plot real trajectories
    traj_ax = plot(X_e_real_reg{i}(:,1), X_e_real_reg{i}(:,2),...
                    "Color", Trayectory_color,'LineWidth',3);
    traj0_ax = plot(X_e_real_reg{i}(1,1), X_e_real_reg{i}(1,2),'sq', "Color",...
                    Trayectory_color, 'MarkerSize',7,'LineWidth',10);

    hold off
end

nexttile(layout31h)

title("Result",'Interpreter','latex')
xtickformat('%.2f')
ytickformat('%.2f')
xticks([L_1_l, L_1_u])
yticks([L_2_l, L_2_u])
axis equal
xlim([L_1_l, L_1_u])
ylim([L_2_l, L_2_u])
hold on

% Plot real non-Gaussian defects
for j = 1:n_def_plot
        realdef_ax = plot(def_plot{j}(:,1), def_plot{j}(:,2),...
                          "-.", "LineWidth", 3, "Color", RealDef_color);
end

% Plot centroids
plot(Mu(:,1),Mu(:,2),'.','MarkerSize',15, "Color", RealDef_color)
plot(Mu_found(:,1), Mu_found(:,2), '+', ...
    'LineWidth', 3, 'color', FoundDef_color);
if ~Estim_sol{end}.flag_done 
    plot(Mu_not_found(:,1), Mu_not_found(:,2), '+', ...
        'LineWidth', 3, 'color', NotFoundDef_color);
end

% Plot defects found
if n_def_found >= 1
    for j = 1:n_def_found
        F_def_ax(j) = patch(Elipse_Phi_hat(:,1,j),Elipse_Phi_hat(:,2,j),...
            FoundDef_color,...
            'LineWidth', 3, 'EdgeColor', FoundDef_color, "FaceAlpha",0.2);

        % No uncertainty ellipses
        plot(Elipse_Phi_hat_NoUnc(:,1,j), Elipse_Phi_hat_NoUnc(:,2,j),...
                                    "-.", "LineWidth", 3,...
                                    "Color", FoundDef_color);
        
    end
end

% Plot defects NOT found but still estimated
if ~Estim_sol{end}.flag_done 
        for i = 1:n_def_not_found
            NF_def_ax(i) = patch(Elipse_not_found(:,1,i),...
                                Elipse_not_found(:,2,i),...
                NotFoundDef_color,'LineWidth', 3, 'EdgeColor',...
                NotFoundDef_color, "FaceAlpha",0.2);
        end
        notfoundplot = 1;
end

hold off

layout31h.TileSpacing = 'compact';
layout31h.Padding = 'compact';

% Remove Y Ticks of the last charts except for the first one and the
% probability colorbar (j = 2)
for j = 1:size(layout31h.Children, 1)-1
    if j ~= 2
        layout31h.Children(j).YTick = [];
    end
end

xlabel(layout31h, '$x_1$ [m]','Interpreter','latex', "FontSize", 22)
ylabel(layout31h, '$x_2$ [m]','Interpreter','latex', "FontSize", 22)

set(findall(fig31h,'-property','Interpreter'),'Interpreter','latex') 
set(findall(fig31h,'-property','TickLabelInterpreter'), ...
    'TickLabelInterpreter','latex')
set(findall(fig31h, "-property", "FontSize"), "FontSize", 22)
colormap(brewermap(15,"-Blues"))

%% Sensor coverage plots

Sensor_color = hex2rgb("#88419d");
fig32h = figure(32);
pcolor(x_1_grid, x_2_grid,...
        reshape(Phi_hat_x(:,1), length(x_2), length(x_1)),...
        "EdgeColor","none","FaceColor","interp")
title("Coverage")
xlabel('$x_1$ [m]')
ylabel('$x_2$ [m]')
axis equal
xlim([L_1_l, L_1_u])
ylim([L_2_l, L_2_u])
xtickformat('%.2f')
ytickformat('%.2f')

hold on
plot(X_e_reg(:,1,1), X_e_reg(:,2,1),...
        'LineWidth',2, 'Color', 'black')
plot(X_e_reg(1,1,1), X_e_reg(1,2,1),...
        'ksq','MarkerSize',17,'LineWidth',3)

P_s = [-9.11, -20;
       -11.8, -19.7;
       -14.34, -18.81;
       -16.62, -17.38;
       -18.53, -15.47;
       -19.98, -13.19;
       -20.87, -10.65;
       -21.18, -7.97;
       -20.9, -5.28;
       -20.01, -2.73;
       -10.66, 16.89;
       -8.83, 19.65;
       -6.30, 21.80;
       -3.28, 23.16;
       0, 23.62;
       3.28, 23.16;
       6.30, 21.80;
       8.83, 19.65;
       10.66, 16.89;
       20.01, -2.73;
       20.9, -5.28;
       21.18, -7.97;
       20.87, -10.65;
       19.98, -13.19;
       18.53, -15.47;
       16.62, -17.38;
       14.34, -18.81;
       11.8, -19.7;
       9.11, -20]*1e-3;

vertcs_x = P_s(:,1) + X_e_reg(:,1,1)';
vertcs_y = P_s(:,2) + X_e_reg(:,2,1)';
patch(vertcs_x, vertcs_y, Sensor_color, "FaceAlpha", 0.5, "EdgeColor", "none")

hold off

set(findall(fig32h,'-property','Interpreter'),'Interpreter','latex') 
set(findall(fig32h,'-property','TickLabelInterpreter'), ...
    'TickLabelInterpreter','latex')
set(findall(fig32h, "-property", "FontSize"), "FontSize", 22)
colormap(brewermap(15,"-Blues"))

%% Result chart alone

columnas = 4;
filas = ceil((n_iter + 1)/columnas);

fig33h = figure(33);
layout33h = tiledlayout(fig33h, filas, columnas);

nexttile(layout33h)

title("Result",'Interpreter','latex')
xlabel('$x_1$ [m]','Interpreter','latex')
ylabel('$x_2$ [m]','Interpreter','latex')
xtickformat('%.2f')
ytickformat('%.2f')
xticks([L_1_l, L_1_u])
yticks([L_2_l, L_2_u])
axis equal
xlim([L_1_l, L_1_u])
ylim([L_2_l, L_2_u])
hold on

% Plot real non-Gaussian defects
for j = 1:n_def_plot
        realdef_ax = plot(def_plot{j}(:,1), def_plot{j}(:,2),...
                          "-.", "LineWidth", 3, "Color", RealDef_color);
end

% Plot centroids
plot(Mu(:,1),Mu(:,2),'.','MarkerSize',15, "Color", RealDef_color)
plot(Mu_found(:,1), Mu_found(:,2), '+', ...
    'LineWidth', 3, 'color', FoundDef_color);
if ~Estim_sol{end}.flag_done 
    plot(Mu_not_found(:,1), Mu_not_found(:,2), '+', ...
        'LineWidth', 3, 'color', NotFoundDef_color);
end


% Plot found defects ellipses
if n_def_found >= 1
    for j = 1:n_def_found
        F_def_ax(j) = patch(Elipse_Phi_hat(:,1,j),Elipse_Phi_hat(:,2,j),...
            FoundDef_color,...
            'LineWidth', 3, 'EdgeColor', FoundDef_color, "FaceAlpha",0.2);

        % No uncertainty ellipses
        plot(Elipse_Phi_hat_NoUnc(:,1,j), Elipse_Phi_hat_NoUnc(:,2,j),...
                                    "-.", "LineWidth", 3,...
                                    "Color", FoundDef_color);
        
    end
end

% Plot NOT found defects but still estimated
if ~Estim_sol{end}.flag_done 
        for i = 1:n_def_not_found
            NF_def_ax(i) = patch(Elipse_not_found(:,1,i),...
                        Elipse_not_found(:,2,i), ...
                        NotFoundDef_color,'LineWidth', 3, 'EdgeColor',...
                        NotFoundDef_color, "FaceAlpha",0.2);
        end
        notfoundplot = 1;
end

hold off


set(findall(fig33h,'-property','Interpreter'),'Interpreter','latex') 
set(findall(fig33h,'-property','TickLabelInterpreter'), ...
    'TickLabelInterpreter','latex')
set(findall(fig33h, "-property", "FontSize"), "FontSize", 22)
colormap(brewermap(15,"-Blues"))