% lmi for solving learning gains in the preprints <Modified Robust ILC-Based PI Control for Batch Processes With
% Time-Varying Uncertainties:A 2D FM Model-Based Approach>
% by Shoulin Hao, Tao Liu
% 2018-01-03 
% Written by Shou-Lin Hao

clear
clc
close all
%非积分x轴 gamma=200
% A = [1.5730 1;-0.8920 0];
% B = [1.239;-0.9282];
% C = [1,0];
% E = eye(2); FA = [0.0804 0;-0.0304 0]; FB = [0.062;-0.0464];

%非积分y轴 gamma=200
% A = [1.5230 1;-0.690 0];
% B = [1.231;-0.7612];
% C = [1,0];
% E = eye(2); FA = [0.0104 0;-0.0104 0]; FB = [0.26e-5;-0.25e-5];

%积分x轴 gamma=40000
% A = [1.6907 1;-0.6907 0]; 
% B = [1.2869e-4;0];
% C = [1 0];
% E = eye(2); FA = [0.003 0;-0.003 0]; FB = [0.52e-5;-0.42e-5];
%积分y轴 gamma=40000

A = [1.6426 1;-0.6426 0]; 
B = [1.5624e-4;0];
C = [1 0];
E = eye(2); FA = [0.0304 0;-0.0304 0]; FB = [0.2e-5;-0.7e-5];
% system dimension
n = size(A,1); m = size(B,2); l = size(C,1);

gamma = 40000;
sigmat =1;
sigmak = 1;

% PI controller obtained from LMIforPIcontrollerwithPoleCons
% load Data_PIcontroller_gamma15_alpha0.5_r0.45.mat
% load Data_PIcontroller_gamma5_alpha0.5_r0.45.mat
load myPI.mat


Q1 = sdpvar(n);
Q2 = sdpvar(l);
Q3 = sdpvar(l);
Qt = sdpvar(n+2*l);
Qk = sdpvar(n+2*l);
hat_L1 = sdpvar(l);
hat_L2 = sdpvar(l);
hat_L3 = sdpvar(l);
eps = sdpvar(1);

Q = blkdiag(Q1,Q2,Q3);


Omega1_11 = (A-B*(Kp+Ki)*C)*Q1;
Omega1_12 = B*(Ki*Q2+(Kp+Ki)*hat_L1);
Omega1_13 = B*(Kp+Ki)*hat_L2;
Omega1_21 = -C*Q1;
Omega1_22 = Q2+hat_L1;
Omega1_23 = hat_L2;
Omega1_31 = -C*(A-B*(Kp+Ki)*C)*Q1;
Omega1_32 = -C*B*(Ki*Q2+(Kp+Ki)*hat_L1);
Omega1_33 = -C*B*(Kp+Ki)*hat_L2;

Omega1 = [Omega1_11 Omega1_12 Omega1_13;
          Omega1_21 Omega1_22 Omega1_23;
          Omega1_31 Omega1_32 Omega1_33];

Omega2 = [zeros(n,n) zeros(n,l)  B*(Kp+Ki)*hat_L3;
          zeros(l,n) zeros(l,l)  hat_L3;
          zeros(l,n) zeros(l,l)  Q3-C*B*(Kp+Ki)*hat_L3];
      
Omega3 = [zeros(n,l);zeros(l);Q3];

Omega4 = [Q1*(FA-FB*(Kp+Ki)*C)';
          (Ki*Q2+(Kp+Ki)*hat_L1)'*FB';
          hat_L2'*(Kp+Ki)'*FB'];
      
Omega5 = [zeros(n);zeros(l,n);hat_L3'*(Kp+Ki)'*FB'];

Psi = [E;zeros(1,size(E,2));-C*E];
Dg = [eye(n);zeros(l,n);-C];
     
LMI1 = [-Q+eps*Psi*Psi'  Omega1     Omega2      Dg             zeros(n+2*l,1) zeros(n+2*l,2);
       Omega1'         -Qt        zeros(4)    zeros(4,2)     Omega3         Omega4;
       Omega2'         zeros(4)   -Qk         zeros(4,2)     zeros(4,1)     Omega5;
       Dg'             zeros(2,4) zeros(2,4)  -gamma*eye(2)  zeros(2,1)     zeros(2);
       zeros(1,4)      Omega3'    zeros(1,4)  zeros(1,2)     -gamma         zeros(1,2);
       zeros(2,4)      Omega4'    Omega5'     zeros(2)       zeros(2,1)     -eps*eye(2)];
  
LMI2 = sigmat*Qt+sigmak*Qk-Q;

LMIs = [LMI1<=0,LMI2<=0,Q1>=0,Q2>=0,Q3>=0,Qt>=0,Qk>=0];

options = sdpsettings('solver','sedumi','verbose',0);

optimize(LMIs,[],options); 



Q = value(Q);
Q1 = value(Q1);
Q2 = value(Q2);
Q3 = value(Q3);
Qt = value(Qt);
Qk = value(Qk);
hat_L1 = value(hat_L1);
hat_L2 = value(hat_L2);
hat_L3 = value(hat_L3);

% feasibility verification
pos1 = min(eig(Qt));
pos2 = min(eig(Qk));
pos3 = min(eig(Q));
pos = min([pos1,pos2,pos3])
neg1 = max(eig(value(LMI1)));
neg2 = max(eig(value(LMI2)));
neg = max([neg1,neg2])

if neg>=0 || pos <=0
    disp('No solution can be found!')
else
    disp('ILC controller parameters are:')
    L1 = hat_L1*inv(Q2)
    L2 = hat_L2*inv(Q2)
    L3 = hat_L3*inv(Q3)
    save('myILC.mat','L1','L2','L3');
end


% optimal gamma_ilc = 15.8893, for sigmat = 1; sigmak = 1.0; load Data_PIcontroller_gamma5_alpha0.5_r0.45.mat

























