% For nozzle process 
% G=(1.239z^(-1)-0.9282z^(-2))/(1-1.607z^(-1)+0.6086z^(-2))   Shi Jia's AIChE 2006
% PI parameters from H infinity LMI design with pole constraint
% ILC parameters is derived based on 2D FM model
% Written by Shou-Lin Hao
% 2018-01-08
% case 2: time-invariant uncertainties

clear
clc
close all

MyGlobal

%-------------------------------------------------------------------------%
%                          simulation parameters 
%-------------------------------------------------------------------------%
SYS.Sim.StartTime   = 0;
SYS.Sim.StopTime    = 200;
SYS.Sim.SampleTime  = 1;                % SYS.Process.SampleTime;
SYS.Sim.TimePoints  = [SYS.Sim.StartTime:SYS.Sim.SampleTime:SYS.Sim.StopTime]';
CycleLength         = 500;
SYS.Sim.CycleLength = CycleLength;
t                   = SYS.Sim.TimePoints;  
alpha = 0.1;    % model uncertainty size
%-------------------------------------------------------------------------%
%                           system parameters
%-------------------------------------------------------------------------%

% 
A = [1.5730 1;-0.8920 0];
B = [1.239;-0.9282];
C = [1,0];
E = eye(2); FA = [0.0804 0;-0.0304 0]; FB = [0.062;-0.0464];
% A = [1.6907 1;-0.6907 0]; 
% B = [1.2869e-4;0];
% C = [1 0];
% E = eye(2); FA = [0.003 0;-0.003 0]; FB = [0.52e-5;-0.42e-5];
K2 =85.1424;
K1 =5.5148e+03;
n = size(A,1);                          % system dimensions
m = size(B,2); 
l = size(C,1);

x0             = [0;0];                 % initial state
SYS.Process.x0 = x0; 

SYS.Process.A = A;                      % Observable canonical form 
SYS.Process.B = B;
SYS.Process.C = C;

SYS.Process.Dim_A = n;                  % Obtain the system dimension
SYS.Process.Dim_B = m;
SYS.Process.Dim_C = l;

SYS.Process.U_E  = E;                   % Get the uncertainty structure
SYS.Process.U_FA = FA;
SYS.Process.U_FB = FB;

%-------------------------------------------------------------------------%
%              Generate the desired output trajectory
%-------------------------------------------------------------------------%
kr1 = 200;                              % magnitude of the first profile
kr2 = 300;                              % magnitude of the final profile
M1  = 100;                              % time of the first profle
M2  = 20;                               % slope of the second profile
M3  = 80;                               % time of the final profle
Yr(1: M1+1,1) = kr1;                    % The first profile
for i = 1: 1: M2
    Yr(M1+1+i,1) = kr1+5*i;
end
Yr(M1+M2+1: M1+M2+M3+1) = kr2;
SYS.Profile.Yr = Yr;
SYS.Profile.Yr = 5*sin(0.05*0.25*pi*t);
%-------------------------------------------------------------------------%
%         Get the PI design parameters from the LMI algorithm
%-------------------------------------------------------------------------%
Ki =0.0045;
Kp =0.5895;
% Ki =50.1424;
% Kp =5.5148e+03;
%-------------------------------------------------------------------------%
%         Get the ILC design parameter from the LMI algorithm
%-------------------------------------------------------------------------%
% 
L1 =-0.0111;


L2 =0.2197;

% L1 = -0.070;
% 
% 
% L2 = 0.07;
% load Data_ILC_gamma110_sigmak2.4.mat
%-------------------------------------------------------------------------%
%                       Generate load disturbance
%-------------------------------------------------------------------------%
for i=1: 1: length(t)
   LD(i,1)=sin(i+rand*pi);
end
SYS.Profile.LD=LD;
% figure 
% plot(t,LD)

%-------------------------------------------------------------------------%
%          Initial run of the PID closed-loop control system
%-------------------------------------------------------------------------%
% rand('state',0)                        % reset the random number generator to its initial state
SYS.Rd = alpha*rand;
u = [SYS.Profile.Yr, SYS.Profile.LD];     

[T,X,Y,U,E] = sim('initial_first');  

YL_PI = Y;                                % save real output   
UL_PI = U;                                % save control input
EL_PI = E;                                % save tracking error

%  plot(t,YL_PI)
% ATE0=sum(abs(YL_PI-SYS.Profile.Yr))/length(T);

%-------------------------------------------------------------------------%
%          Initialization of ILC memory and Process State
%-------------------------------------------------------------------------%
YsL = SYS.Profile.Yr;                      % Initialization of the setpoint command in the previous cycle
EL1(1: length(t)-1,1) = E(2: length(t),1); % Initialization of the one-step ahead output tracking error in the previous cycle
EL1(length(t),1) = E(length(t),1);         % The final value is adopted for the final prediction

% Compute the integral of the setpoint tracking error in the previous cycle
sumE = 0;                                  
EsSumL = zeros(length(t),1);           
for i = 1:1:length(t)
    sumE = sumE+E(i,1);
    EsSumL(i,1) = sumE;                      % Store the integral of the setpoint tracking error in the last cycle
end

%-------------------------------------------------------------------------%
%                      ILC Simulation procedure
%-------------------------------------------------------------------------%
% rand('state',0)                             % reset the random number generator to its initial state

for CycleNo = 1:1:CycleLength
    SYS.Rd = alpha*rand;                               % rand =>Fix or change the model uncertainties in A and B
    u = [SYS.Profile.Yr,YsL,EL1,EsSumL,SYS.Profile.LD];  % input of simulation file 
    [T,X,Y,U,E,EsSum,Ys] = sim('DILC');  
    
    % update the memory
    YsL = Ys; 
    EsSumL = EsSum;  
    EL1(1: length(t)-1,1) = E(2: length(t),1);  
    EL1(length(t),1) = E(length(t),1);  
    plot(t,Y);
    xlabel(['第',num2str(CycleNo),'代']);
    pause(0.5);
    Yk(:,CycleNo) = Y;                % save the current cycle information for plot
    Uk(:,CycleNo) = U;                % save the control signal added with the equilibrium value
    Ek(:,CycleNo) = E;                % save the output dynamic errors in the current cycle
end

Yk(:,2:CycleNo)=Yk(:,1:CycleNo-1);
Yk(:,1) = YL_PI;
Uk(:,2:CycleNo)=Uk(:,1:CycleNo-1);
Uk(:,1) = UL_PI;
%-------------------------------------------------------------------------%
%               Plot the simulation results 
%-------------------------------------------------------------------------%
%%
figure
subplot(2,1,1)
plot(t,SYS.Profile.Yr,'b','linewidth',1)
hold on
plot(t,Yk(:,1),'r:','linewidth',2)
plot(t,Yk(:,CycleNo/5),'b--','linewidth',2)
plot(t,Yk(:,CycleNo),'k','linewidth',2)
legend('Desired profile','Batch 1','Batch 2','Batch 20')
ylabel('Process output')
grid


subplot(2,1,2)
plot(t,Uk(:,1),'r:','linewidth',2)
hold on
plot(t,Uk(:,CycleNo/2),'b--','linewidth',2)
plot(t,Uk(:,CycleNo),'k','linewidth',2)
legend('Batch 1','Batch 2','Batch 100')
xlabel('Step(t)')
ylabel('Input signal')
grid

for CycleNo=1:1:SYS.Sim.CycleLength
    ATE(CycleNo, 1)=sum(abs(Yk(:,CycleNo)-SYS.Profile.Yr))/length(t);
end


CI=[1: 1: SYS.Sim.CycleLength]';  % Make the cycle vector
figure
plot(CI,ATE)
xlabel('Cycle Number')
ylabel('ATE')
grid





