%% Search space \Omega = [L_1_l, L_1_u] \times [L_2_l, L_2_u]

n = 2; 

L_1_l = 0.0;
L_1_u = 0.28;
dx_1 = (L_1_u - L_1_l)/50;

L_2_l = 0.0;
L_2_u = 0.20;
dx_2 = (L_2_u - L_2_l)/50;

% Spatial dimensions \mathbf{x} = [x_1 x_2]^T
x_1 = (L_1_l:dx_1:L_1_u)';
x_2 = (L_2_l:dx_2:L_2_u)';

% Search space bounds (L_i_l = lower bounds, L_i_u = upper bounds)
L_i_l = [L_1_l, L_2_l];
L_i_u = [L_1_u, L_2_u];

% Lengths
L_1 = L_1_u - L_1_l;
L_2 = L_2_u - L_2_l;

[x_1_grid, x_2_grid] = meshgrid(x_1, x_2);

% Discretized search space
Omega = [reshape(x_1_grid,[],1), reshape(x_2_grid,[],1)];

%% Real PDF (Coins)

% --------------------------3 Defects
% 
% Mu = [0.14, 0.04;
%       0.03, 0.17;
%       0.24, 0.17];
% 
% n_def = height(Mu);
% 
% def_1_rad = [16.25e-3/2, 16.25e-3/2];
% def_2_rad = def_1_rad;
% def_3_rad = def_1_rad;
% 
% eig_V = eye(2);
% 
% def_D_1 = diag(def_1_rad);
% def_D_2 = diag(def_2_rad);
% def_D_3 = diag(def_3_rad);
% 
% def_Sd_1 = eig_V * def_D_1 * eig_V' / 3;
% def_Sd_2 = eig_V * def_D_2 * eig_V' / 3;
% def_Sd_3 = eig_V * def_D_3 * eig_V' / 3;
% 
% Cov_1 = def_Sd_1 * def_Sd_1;
% Cov_2 = def_Sd_2 * def_Sd_2;
% Cov_3 = def_Sd_3 * def_Sd_3;
% 
% Sigma = cat(3, Cov_1, Cov_2, Cov_3);

% -------------------------------2 Defects
% 
% Mu = [0.0675, 0.1310;
%       0.2180, 0.0610];
% 
% n_def = height(Mu);
% 
% def_1_rad = [0.5e-2, 1e-2];
% def_2_rad = [1e-2, 0.5e-2];
% 
% eig_V = eye(2);
% 
% def_D_1 = diag(def_1_rad);
% def_D_2 = diag(def_2_rad);
% 
% def_Sd_1 = eig_V * def_D_1 * eig_V' / 3;
% def_Sd_2 = eig_V * def_D_2 * eig_V' / 3;
% 
% Cov_1 = def_Sd_1 * def_Sd_1;
% Cov_2 = def_Sd_2 * def_Sd_2;
% 
% Sigma = cat(3, Cov_1, Cov_2);

% ---------------------------- 1 Defect
% Mu = [0.14, 0.10];
% 
% n_def = height(Mu);
% 
% def_1_rad = [18.75e-3/2, 18.75e-3/2]; % 2 cents coin
% 
% eig_V = eye(2);
% 
% def_D_1 = diag(def_1_rad);
% 
% def_Sd_1 = eig_V * def_D_1 * eig_V' / 3;
% 
% Cov_1 = def_Sd_1 * def_Sd_1;
% 
% Sigma = Cov_1;

% ---------------------------- 0 Defect
% Mu = [];
% n_def = 0;
% Sigma = [];
% Phi_x = zeros(size(Omega,1),1);
% def_1_rad = [18.75e-3/2, 18.75e-3/2];

%% Non-Gaussian Case
% Centroids
C_r_1 = [0.23, 0.165];   
% rotation angles
theta_r_1 = [0; 0];   
% Lengths (width, height)
rect_lens_1 = [0.02, 0.003];  

def_1 = rectangular_def(Omega, C_r_1, theta_r_1, rect_lens_1);

C_r_2 = [0.01, 0.165];   
theta_r_2 = 0;   
rect_lens_2 = [0.01, 0.01];    
def_2 = rectangular_def(Omega, C_r_2, theta_r_2, rect_lens_2);

C_r_3 = [0.12, 0.04;
         0.12, 0.036]; 
theta_r_3 = [0, 0];   
rect_lens_3 = [0.01, 0.003;
               0.003, 0.005];    
def_3 = rectangular_def(Omega, C_r_3, theta_r_3, rect_lens_3);

Mu = [def_1.Center; def_2.Center; def_3.Center];

pi_1 = 1;
pi_2 = 1;
pi_3 = 1;

Phi_x = pi_1*def_1.pdf + pi_2*def_2.pdf + pi_3*def_3.pdf;
    
n_def = height(Mu);

% Real PDF (For the Gaussian case)
% gm_dist = gmdistribution(Mu, Sigma);
% Phi_x = pdf(gm_dist, Omega);
%
% Sigma_ast_Phi = zeros(size(Sigma));
% for j = 1:n_def
%     % 3*Standard deviation that represents 99% of data
%     Sigma_ast_Phi(:,:,j) = 3*sqrtm(Sigma(:,:,j)); 
% end

% ------------plotting (for debbuging Gaussian case)
% nbDrawingSeg = 1000;
% tmp_vec = linspace(-pi, pi, nbDrawingSeg)';
% Elipse_Phi = zeros(height(tmp_vec), 2, n_def); % Elipse
% for j = 1:n_def  
%     Elipse_Phi(:,:,j) = [cos(tmp_vec), sin(tmp_vec)] * real(Sigma_ast_Phi(:,:,j)) + repmat(Mu(j,:),nbDrawingSeg,1);
% end
% 
% figure(1)
% pcolor(x_1_grid, x_2_grid, reshape(Phi_x, length(x_2), length(x_1)),...
%        "FaceColor","interp","EdgeColor","none")
% xlim([L_1_l, L_1_u])
% ylim([L_2_l, L_2_u])
% title("Real PDF",'Interpreter','latex')
% xlabel('$x_1$ [m]','Interpreter','latex')
% ylabel('$x_2$ [m]','Interpreter','latex')
% axis equal tight
% grid on
% hold on
% for j = 1:n_def
%     plot(Elipse_Phi(:,1,j), Elipse_Phi(:,2,j), "w", "LineWidth",1.3)
% end
% plot(Mu(:,1), Mu(:,2), ".", "MarkerSize",20)
% hold off


%% Uniform PDF as an initial guess

Phi_hat_x_1 = unifpdf(x_1, L_1_l, L_1_u);
Phi_hat_x_2 = unifpdf(x_2, L_2_l, L_2_u);

[Phi_hat_x_1_grid, Phi_hat_x_2_grid] = meshgrid(Phi_hat_x_1, Phi_hat_x_2);
Phi_hat_x = prod([reshape(Phi_hat_x_1_grid,[],1), reshape(Phi_hat_x_2_grid,[],1)], 2);

%% Fourier coefficients for the first reference PDF

% Coefficients per dimension
K = 12;

% Index vectors set
k_1 = (0:K-1)';
k_2 = (0:K-1)';

[k_1_grid, k_2_grid] = meshgrid(k_1, k_2);

K_cal = [reshape(k_1_grid,1,[]); reshape(k_2_grid,1,[])];

% Parameters struct
Par_struct.K = K;
Par_struct.n = n;
Par_struct.K_cal = K_cal;
Par_struct.Omega = Omega;
Par_struct.dx_1 = dx_1;
Par_struct.dx_2 = dx_2;
Par_struct.L_i_l = L_i_l;
Par_struct.L_i_u = L_i_u;

[phi_k_reg, f_k_reg, h_k_reg] = FourierCoef_RefPDF(Phi_hat_x, Par_struct);

%% Initial conditions and parameters

N = 200;            % Number of samples for ergodic trajectory
t_f = 20;           % Time window per iteration
T_s = t_f/N;        % Sampling time
t = (0:T_s:t_f)';   % Time vector

% Initial states z = [z_1; z_2; z_3; z_4] = [x_1; x_1_dot; x_2; x_2_dot]
z_0 = [2*0.28/3; 0.0; 0.10; 0];

% Lambda pre-computation
p = 2;
Lambda_k = (1 + vecnorm(K_cal, p, 1)').^(-(n + 1)/2);

% Time vector for a 100 Hz spline 
% (frequency for sending messages to the robot through ROS2)
freq_spline = 100;
T_s_spline = 1/freq_spline;
t_spline = (0:T_s_spline:t_f)';

%% Loop for the Search task
n_iter_max = 10; 

% sensor uncertainty radius
r_s = 2.36e-2; 

% Registers
z_reg = zeros(N+1, 4, n_iter_max);
u_reg = zeros(N, 2, n_iter_max);
X_e_reg = zeros(N+1, 2, n_iter_max);
X_e_dot_reg = zeros(N+1, 2, n_iter_max);
phi_k_REG = zeros(K^n, 1, n_iter_max);
Phi_hat_x_reg = zeros(height(Omega), 1, n_iter_max + 1);
X_e_spline_reg = zeros(length(t_spline), 2, n_iter_max);
X_e_dot_spline_reg = zeros(length(t_spline), 2, n_iter_max);
u_spline_reg = zeros(length(t_spline) - 1, 2, n_iter_max);
% Data --> (Time - Position - Measurements - Clean measurements)
Data_t_Xe_V_reg = NaN(4*length(t_spline), 6, n_iter_max);

% Initializations
z_act = z_0;
phi_k_act = phi_k_reg;
Phi_hat_x_act = Phi_hat_x;

% Parameters for PDF Estimator
Par_PDF.Omega = Omega;
Par_PDF.dx_1 = dx_1;
Par_PDF.dx_2 = dx_2;
% Maximum possible defects to be found (used for cluster evaluation)
Par_PDF.D_max = 10; 

% Threshold definitions
thres_meas = 60.0541;
thres_vel = 0.0501;
thres_absD = 45.8505;

Thresholds = [thres_meas; thres_vel; thres_absD];

Par_PDF.Prev_Data = [];
Par_PDF.Prev_numComponents = [];

% Define the dimensions of the registers for the defects found with an
% initial value (these has to be removed at the end)
Par_PDF.Prev_Mu_found = [0, 0];
Par_PDF.Prev_Sigma_found = [0, 0; 0, 0];
Par_PDF.NoDataIterCounter = 0;

n_iter = n_iter_max;

% Total variation condition to find a defect
% Par_PDF.Thres_Variation = sum(def_1_rad, 2) + 2*r_s + 0.005;
Par_PDF.Thres_Variation = 0.02 + 2*r_s + 0.005;
% Minimum axes lengths of gaussian ellipses (0 = not using this constraint)
Par_PDF.MinAxisLengths = 0;
% Distance needed to consider more than one single defect
Par_PDF.OneClustDistLimit = 2*0.03 + 2*r_s + 0.015;
Par_PDF.flag_ExplorationStage = true;

% Parameters definition for the Variation constraint function

% Percentage of maximum constraint value to match with the first KL value
nu_p = 0.35;

% D_KL that matches MaxVarCons
Par_PDF.D_KL_bar_u = []; % computed in estimator 
% Little offset under Variation Threshold for numerical stability
Par_PDF.eps = 0.001;

% Maximum Variation Constraint Computation
Par_PDF.MaxVarCons = nu_p*(L_1 + L_2) + (1 - nu_p)*...
                     (Par_PDF.Thres_Variation - Par_PDF.eps);
