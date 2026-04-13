function [Y,u,E,Es_int,Ys] = controller(A,B,C,Yr,Ysl,E_t_L,Es_int_L,LD)
global time_point
global time_point_size
global PI_p
global ILC_p
Ex  = eye(2);                            % uncertainty structure
FAx = [0.0804, 0; -0.0304, 0]; 
FBx = [0.062; -0.0464]; 
Kp=PI_p.x.Kp;
Ki=PI_p.x.Ki;
L1=ILC_p.x.L1;
L2=ILC_p.x.L2;
L3=ILC_p.x.L3;
Y(1)=0;
Es_int(1)=0;
E(1)=0;
x_state=[0;0];
Es(1)=0;
for k=time_point
    Ax=A;
    Bx=B;
    Rd=0.1*rand;
    E(k)=Yr(k)-Y(k);
    if k==1
        Ys(k)=Ysl(k)+L1*(Es_int(1)-Es_int_L(1))+L2*E(k)+L3*E_t_L(k);
    else
        Ys(k)=Ysl(k)+L1*(Es_int(k-1)-Es_int_L(k-1))+L2*E(k)+L3*E_t_L(k);
    end
    Es(k)=Ys(k)-Y(k);
    if k==1
        Es_int(k)=Es(k);
    else
        Es_int(k)=Es_int(k-1)+Es(k);
    end
    u(k)=Kp*Es(k)+Ki*Es_int(k);
    Ax=Ax+Ex*Rd*FAx;
    Bx=Bx+Ex*Rd*FBx;
    x_state=A*x_state+B*u(k);
    Y(k+1)=C*x_state+LD(k);
end

end

