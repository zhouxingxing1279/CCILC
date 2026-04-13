% LMI for PI controller design with pole constraints
% by Shoulin Hao
% 2017-12-27 


clear
clc
close all


%非积分x轴 gamma=10
% A = [1.5730 1;-0.8920 0];
% B = [1.239;-0.9282];
% C = [1,0];
% E = eye(2); FA = [0.0804 0;-0.0304 0]; FB = [0.062;-0.0464];

%非积分y轴 gamma=10
% A = [1.5230 1;-0.690 0];
% B = [1.231;-0.7612];
% C = [1,0];
% E = eye(2); FA = [0.0104 0;-0.0104 0]; FB = [0.26;-0.25];

%积分x轴 gamma=20000
% A = [1.6907 1;-0.6907 0]; 
% B = [1.2869e-4;0];
% C = [1 0];
% E = eye(2); FA = [0.003 0;-0.003 0]; FB = [0.52e-5;-0.42e-5];
%积分y轴 gamma=20000

A = [1.6426 1;-0.6426 0]; 
B = [1.5624e-4;0];
C = [1 0];
E = eye(2); FA = [0.0304 0;-0.0304 0]; FB = [0.2e-5;-0.7e-5];


% system dimension
n = size(A,1); m = size(B,2); l = size(C,1);

hat_E = [E;zeros(l,size(E,2))];
hat_D = [eye(n);zeros(l,n)];
hat_C = [-C zeros(size(C,1),1)];
gamma =20000;
r = 0.45;
alpha = 0.5;
beta1 = 1-abs(alpha);
beta2 = 1/(inv(beta1)-1);

P1 = sdpvar(n);
P3 = sdpvar(l);
P2 = sdpvar(n,l);
R1 = sdpvar(m,n);
R2 = sdpvar(m,l);
eps = sdpvar(1);

X1 = [A*P1-B*R1,A*P2-B*R2;             % hat_A*P
     -C*P1+P2',-C*P2+P3];
       
X2 = [P1*FA'-R1'*FB';                  % P*hat_F'
      P2'*FA'-R2'*FB'];
       
P = [P1 P2;P2' P3];
T11 = -alpha*(X1+X1')+(alpha^2-r^2)*P+eps*(alpha^2)*hat_E*hat_E';
T12 =  zeros(n+l,size(hat_D,2));
T13 = X1'-eps*alpha*hat_E*hat_E';
T14 = P*hat_C';
T15 = zeros(n+l,size(hat_D,1));
T16 = X2;
T22 = -inv(beta1)*(gamma^2)*eye(size(hat_D,2));
T23 = hat_D';
T24 = zeros(size(hat_D,2),size(hat_C,1));
T25 = hat_D';
T26 = zeros(size(hat_D,2),size(FA,1));
T33 = -P+eps*alpha*hat_E*hat_E';
T34 = zeros(n+l,size(hat_C,1));
T35 = zeros(n+l,size(hat_D,1));
T36 = zeros(n+l,size(FA,1));
T44 = -inv(beta1)*eye(size(hat_C,1));
T45 = zeros(size(hat_C,1),size(hat_D,1));
T46 = zeros(size(hat_C,1),size(FA,1));
T55 = -beta2*P;
T56 = zeros(n+l,size(FA,1));
T66 = -eps*eye(size(FA,1));


T = [T11  T12  T13  T14  T15 T16;
     T12' T22  T23  T24  T25 T26;
     T13' T23' T33  T34  T35 T36;
     T14' T24' T34' T44  T45 T46;
     T15' T25' T35' T45' T55 T56;
     T16' T26' T36' T46' T56' T66];
 
 
LMIs = [T<=0,P>=0,eps>=0];

options = sdpsettings('solver','sedumi','verbose',1);
optimize(LMIs,[],options); 

P = value(P);
R1 = value(R1);
R2 = value(R2);
neg = max(eig(value(T)))
pos = min(eig(P))
eps = value(eps)

if neg>=0 || pos <=0
    disp('No solution can be found!')
else
    disp('PI controller parameters are:')
    PI = [R1 R2]*inv(P);
    hat_K2 = PI(:,3);
    hat_K1 = PI(:,1:2);
    Ki = -hat_K2
    Kp = hat_K1*C'*inv(C*C')+hat_K2
    save("myPI.mat",'Kp','Ki');
end

A = A+E*FA;
B = B+E*FB;
% eig([A-B*(Kp+Ki)*C B*Ki;-C 1])




% K1 = 1.3336, K2 = 2.7835e-05, optimal gamma=1.102
% K1 = 1.2955, K2 = 0.2822,  gamma=5














