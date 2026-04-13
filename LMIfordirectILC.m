
clearA = [1.6907 1;-0.6907 0]; 
B = [1.2869e-4;0];
C = [1 0];
E = eye(2); FA = [0.003 0;-0.003 0]; FB = [0.52e-5;-0.42e-5];
clc
close all
%非积分x轴 gamma=200
% A = [1.5730 1;-0.8920 0];
% B = [1.239;-0.9282];
% C = [1,0];
% E = eye(2); FA = [0.0804 0;-0.0304 0]; FB = [0.062;-0.0464];
% K2 =0.0045;
% K1=0.5895;
% gamma=100;
%非积分y轴 gamma=200
% A = [1.5230 1;-0.690 0];
% B = [1.231;-0.7612];
% C = [1,0];
% E = eye(2); FA = [0.0104 0;-0.0104 0]; FB = [0.26e-5;-0.25e-5];
% K2 =0.0061;
% K1 =0.5426;
% gamma=100;
%积分x轴 gamma=40000
% A = [1.6907 1;-0.6907 0]; 
% B = [1.2869e-4;0];
% C = [1 0];
% E = eye(2); FA = [0.003 0;-0.003 0]; FB = [0.52e-5;-0.42e-5];
% 
% K2=85.1424;
% K1 =5.5148e+03;
% gamma=20000;
%积分y轴 gamma=40000
A = [1.6426 1;-0.6426 0]; 
B = [1.5624e-4;0];
C = [1 0];
E = eye(2); FA = [0.0304 0;-0.0304 0]; FB = [0.2e-5;-0.7e-5];
K2 =79.5694;
K1 =4.2969e+03;
gamma=20000;
% system dimension

n = size(A,1); m = size(B,2); l = size(C,1);




Q1 = sdpvar(n);
Q2 = sdpvar(l);
Q3 = sdpvar(l);

Y1 = sdpvar(1);
Y2 = sdpvar(1);

eps = sdpvar(1);

Q = blkdiag(Q1,Q2,Q3);

A11=-Q;
A21=zeros(4,4);
A31=[(A-B*(K1+K2)*C)*Q1,    B*K2*Q2+B*(K1+K2)*Y1,         B*(K1+K2)*Y2;
    -C*Q1,                  Q2+Y1,                         Y2;
    -C*(A-B*(K1+K2)*C)*Q1,  (-C*B*K2*Q2-C*B*(K1+K2)*Y1),   Q3-C*B*(K1+K2)*Y2];
A41=[-FB*(K1+K2)*C*Q1,      FB*K2*Q2+FB*(K1+K2)*Y1,         FB*(K1+K2)*Y2];
A51=[FA,zeros(2,2);zeros(2,2),zeros(2,2)]*Q;
A61=[zeros(2,1),zeros(2,1),eye(2,2)];
A32=[eye(2,2),-B*(K1+K2),zeros(2,1);
    zeros(1,2),        -1,0;
    -C,       C*B*(K1+K2)-1,0];
A33=[-Q+[eps*(FA*FA')+eps*(FB*FB'),zeros(2,2);zeros(2,2),zeros(2,2)]];
A42=[zeros(2,1)-FB*(K1+K2)];
LMI1=[A11,   A21',     A31',          A41'     ,              A51' ,        A61'       ;

      A21,   -gamma*eye(4,4) ,      A32',          [A42,zeros(2,3)]' ,     zeros(4,4),      zeros(4,2)  ;

      A31,   A32  ,                 A33,           zeros(4,2),             zeros(4,4)     ,  zeros(4,2)      ;

      A41,   [A42,zeros(2,3)],      zeros(2,4),    -eps*eye(2,2),          zeros(2,4),      zeros(2,2)  ;

      A51,   zeros(4,4)  ,          zeros(4,4),    zeros(4,2),             -eps*eye(4,4) ,  zeros(4,2)       ;

      A61,   zeros(2,4),            zeros(2,4),    zeros(2,2),             zeros(2,4) ,      -gamma*eye(2,2)  ; ]
LMIs=[LMI1<=0,Q1>=0,Q2>=0,Q3>=0];

options = sdpsettings('solver','sedumi','verbose',0);
optimize(LMIs,[],options); 

Q = value(Q);
Q1 = value(Q1);
Q2 = value(Q2);
Q3 = value(Q3);

Y1 = value(Y1);
Y2 = value(Y2);

pos = min(eig(Q));
neg = max(eig(value(LMI1)));

if neg>=0 || pos <=0
    disp('No solution can be found!')

else
    L1=Y1*inv(Q2)
    L2=Y2*inv(Q3)
end
