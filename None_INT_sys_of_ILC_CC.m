clear
clc
close all

MyGlobal %设置全局变量

%-------------------------------------------------------------------------%
%                          simulation parameters  仿真参数设置 
%-------------------------------------------------------------------------%

SYS.Sim.StartTime   = 0;
SYS.Sim.StopTime    = 40;
SYS.Sim.SampleTime  = 0.2;                % SYS.Process.SampleTime;
SYS.Sim.TimePoints  = [SYS.Sim.StartTime:SYS.Sim.SampleTime:SYS.Sim.StopTime]';
CycleLength         = 50;
SYS.Sim.CycleLength = CycleLength;
t                   = SYS.Sim.TimePoints; 
alpha = 0.1;    % model uncertainty size 


%-------------------------------------------------------------------------%
%                          x_system parameters x轴系统参数设置
%-------------------------------------------------------------------------%


Ax = [1.5730 1;-0.8920 0];
Bx = [1.239;-0.9282];
C_x = [1,0];
Ex = eye(2); FAx = [0.0804 0;-0.0304 0]; FBx = [0.062;-0.0464];
nx = size(Ax,1);                          % system dimensions
mx = size(Bx,2); 
lx = size(C_x,1);


x0             = [0;0];                 % initial state
SYS.Process.x0 = x0; 

SYS.Process.Ax = Ax;                      % Observable canonical form 
SYS.Process.Bx = Bx;
SYS.Process.C_x = C_x;

SYS.Process.Dim_Ax = nx;                  % Obtain the system dimension
SYS.Process.Dim_Bx = mx;
SYS.Process.Dim_C_x = lx;

SYS.Process.U_Ex  = Ex;                   % Get the uncertainty structure
SYS.Process.U_FAx = FAx;
SYS.Process.U_FBx = FBx;

%-------------------------------------------------------------------------%
%                          y_system parameters y轴系统参数设置
%-------------------------------------------------------------------------%

Ay = [1.5230 1;-0.690 0];
By = [1.231;-0.7612];
Cy = [1,0];
Ey = eye(2); FAy = [0.0104 0;-0.0104 0]; FBy = [0.26;-0.25];
ny = size(Ay,1);                          % system dimensions
my = size(By,2); 
ly = size(Cy,1);

x0             = [0;0];                 % initial state
SYS.Process.x0 = x0; 

SYS.Process.Ay = Ay;                      % Observable canonical form 
SYS.Process.By = By;
SYS.Process.Cy = Cy;

SYS.Process.Dim_Ay = ny;                  % Obtain the system dimension
SYS.Process.Dim_By = my;
SYS.Process.Dim_Cy = ly;

SYS.Process.U_Ey  = Ey;                   % Get the uncertainty structure
SYS.Process.U_FAy = FAy;
SYS.Process.U_FBy = FBy;
%-------------------------------------------------------------------------%
%              产生x轴理想输出
%-------------------------------------------------------------------------%
R=5;
Yrx=R*sin(0.25*0.25*pi*t);
SYS.Profile.Yrx = Yrx;


%-------------------------------------------------------------------------%
%              产生x轴理想输出
%-------------------------------------------------------------------------%
Yry=R*cos(0.25*0.25*pi*t);
SYS.Profile.Yry = Yry;

cx=0.1;
cy=0.2;

%-------------------------------------------------------------------------%
%         Get the PI design parameters from the LMI algorithm
%-------------------------------------------------------------------------%

Kix =0.0045;
Kpx =0.5895;

Kiy =0.0061;
Kpy =0.5426;



%-------------------------------------------------------------------------%
%         Get the ILC design parameter from the LMI algorithm
%-------------------------------------------------------------------------%

L1x =-0.0093;
L2x =-1.4429e-07;
L3x = 0.5147;
L1y = -0.0132;
L2y = 1.0270e-07;
L3y =0.5183;
%-------------------------------------------------------------------------%
%                       Generate load disturbance 产生负载干扰
%-------------------------------------------------------------------------%
for i=1: 1: length(t)
   LDx(i,1)=2*sin(4*i+rand*pi)+cos(2*i+rand*pi);
end
for i=1: 1: length(t)
   LDy(i,1)=2*sin(4*i+rand*pi)+cos(2*i+rand*pi);
end
SYS.Profile.LDx=LDx;
SYS.Profile.LDy=LDy;
% plot(t,LD);
%-------------------------------------------------------------------------%
%          Initial run of the PID closed-loop control system
%-------------------------------------------------------------------------%
% rand('state',0)                        % reset the random number generator to its initial state
SYS.Rdx = alpha*rand;
u = [SYS.Profile.Yrx, SYS.Profile.LDx];     

[T,X,Y_x,Ux,Ex] = sim('initial_first_it_x');  
u = [SYS.Profile.Yry, SYS.Profile.LDy];    
                              % save tracking error
[T,X,Y_y,Uy,Ey] = sim('initial_first_it_y');  

                             % save tracking error
Yx=Y_x;
Yy=Y_y;

%-------------------------------------------------------------------------%
%          Initialization of ILC memory and Process State
%-------------------------------------------------------------------------%
YsLx = SYS.Profile.Yrx;                      % Initialization of the setpoint command in the previous cycle
EL1x(1: length(t)-1,1) = Ex(2: length(t),1); % Initialization of the one-step ahead output tracking error in the previous cycle
EL1x(length(t),1) = Ex(length(t),1);         % The final value is adopted for the final prediction
YsLy = SYS.Profile.Yry;
EL1y(1: length(t)-1,1) = Ey(2: length(t),1); % Initialization of the one-step ahead output tracking error in the previous cycle
EL1y(length(t),1) = Ey(length(t),1);         % The final value is adopted for the final prediction% Initialization of the setpoint command in the previous cycle
% Compute the integral of the setpoint tracking error in the previous cycle
sumE = 0;                                  
EsSumLx = zeros(length(t),1);           
for i = 1:1:length(t)
    sumE = sumE+Ex(i,1);
    EsSumLx(i,1) = sumE;                      % Store the integral of the setpoint tracking error in the last cycle
end
EsSumLy = zeros(length(t),1);           
for i = 1:1:length(t)
    sumE = sumE+Ey(i,1);
    EsSumLy(i,1) = sumE;                      % Store the integral of the setpoint tracking error in the last cycle
end


%-------------------------------------------------------------------------%
%                      ILC Simulation procedure
%-------------------------------------------------------------------------%
% rand('state',0)                             % reset the random number generator to its initial state
for CycleNo = 1:1:CycleLength
    SYS.Rdx = alpha*rand;  
    SYS.Rdy = alpha*rand;     % rand =>Fix or change the model uncertainties in A and B
    u = [SYS.Profile.Yrx,YsLx,EL1x,EsSumLx,SYS.Profile.LDx,SYS.Profile.Yry,YsLy,EL1y,EsSumLy,SYS.Profile.LDy];  % input of simulation file 
    [T,X,Yx,Ux,Ex,EsSumx,Ysx,Yy,Uy,Ey,EsSumy,Ysy] = sim('ILCforNP_PI_2D_FM_Cross_Coupling');  
    % update the memory
    YsLx = Ysx; 
    EsSumLx = EsSumx;  
    EL1x(1: length(t)-1,1) = Ex(2: length(t),1);  
    EL1x(length(t),1) = Ex(length(t),1);  
    YsLy = Ysy; 
    EsSumLy = EsSumy;  
    EL1y(1: length(t)-1,1) = Ey(2: length(t),1);  
    EL1y(length(t),1) = Ey(length(t),1);  
    plot(t,Yx,t,Yy);
    xlabel(['第',num2str(CycleNo),'代']);

    Ykx(:,CycleNo) = Yx;                % save the current cycle information for plot
    Ukx(:,CycleNo) = Ux;                % save the control signal added with the equilibrium value
    Ekx(:,CycleNo) = Ex;                % save the output dynamic errors in the current cycle

    Yky(:,CycleNo) = Yy;                % save the current cycle information for plot
    Uky(:,CycleNo) = Uy;                % save the control signal added with the equilibrium value
    Eky(:,CycleNo) = Ey;                % save the output dynamic errors in the current cycle



end
%%
figure(1);
title("x,y轴跟踪性能");
subplot(2,2,1);
plot(t,Ykx(:,1),"k:",t,Yky(:,1),"b.","LineWidth",2);
hold on;
plot(t,Yrx,"r",t,Yry,"g","LineWidth",1)
xlabel("batch 1");
legend("real x output","real y output","desired x output","desired y output");
subplot(2,2,2);
plot(t,Ykx(:,10),"k:",t,Yky(:,10),"b.","LineWidth",2);
hold on;
plot(t,Yrx,"r",t,Yry,"g","LineWidth",1)
xlabel("batch 10");
legend("real x output","real y output","desired x output","desired y output");
subplot(2,2,3);
plot(t,Ykx(:,30),"k:",t,Yky(:,30),"b.","LineWidth",2);
hold on;
plot(t,Yrx,"r",t,Yry,"g","LineWidth",1)
xlabel("batch 30");
legend("real x output","real y output","desired x output","desired y output");
subplot(2,2,4);
plot(t,Ykx(:,50),"k:",t,Yky(:,50),"b.","LineWidth",2);
hold on;
plot(t,Yrx,"r",t,Yry,"g","LineWidth",1)
xlabel("batch 50");
legend("real x output","real y output","desired x output","desired y output");



figure(2);
title("圆形跟踪性能");
subplot(2,2,1);
plot(Yrx,Yry,'b','LineWidth',2);
hold on
plot(Ykx(:,1),Yky(:,1),'r:','LineWidth',2);
xlim([-11,11]);
ylim([-11,11]);
ylabel("process outpot");
legend('desired output','batch 1');
subplot(2,2,2);
plot(Yrx,Yry,'b','LineWidth',2);
hold on
plot(Ykx(:,10),Yky(:,10),'r:','LineWidth',2);
xlim([-11,11]);
ylim([-11,11]);
ylabel("process outpot");
legend('desired output','batch 10');
subplot(2,2,3);
plot(Yrx,Yry,'b','LineWidth',2);
hold on
plot(Ykx(:,30),Yky(:,30),'r:','LineWidth',2);
xlim([-11,11]);
ylim([-11,11]);
ylabel("process outpot");
legend('desired output','batch 30');
subplot(2,2,4);
plot(Yrx,Yry,'b','LineWidth',2);
hold on
plot(Ykx(:,50),Yky(:,50),'r:','LineWidth',2);
xlim([-11,11]);
ylim([-11,11]);
ylabel("process outpot");
legend('desired output','batch 50');

%%
figure(3);
for CycleNo=1:1:SYS.Sim.CycleLength
    ATEx(CycleNo, 1)=sum(abs(Ykx(:,CycleNo)-SYS.Profile.Yrx))/length(t);
    ATEy(CycleNo, 1)=sum(abs(Yky(:,CycleNo)-SYS.Profile.Yry))/length(t);
end

CI=[1: 1: SYS.Sim.CycleLength]';  % Make the cycle vector
subplot(2,1,1);
plot(CI,ATEx);
xlabel('Cycle Number')
ylabel('ATEx')
grid
subplot(2,1,2);
plot(CI,ATEy);
xlabel('Cycle Number')
ylabel('ATEy')
grid
%%
figure(4);
for CycleNo=1:1:SYS.Sim.CycleLength
    ATE(CycleNo, 1)=abs(sum(sqrt(Ykx(:,CycleNo).*Ykx(:,CycleNo)+Yky(:,CycleNo).*Yky(:,CycleNo))-R))/length(t);
end
CI=[1: 1: SYS.Sim.CycleLength]'; 
plot(CI,ATE);
xlabel('Cycle Number')
ylabel('ATE')
grid




