clc
clear
close all
addpath('./casadi_matlab')
addpath('./utils')
%%
params = Parameters();
Tsim = 20;
[log_x,log_ref,log_u] = simulate(Tsim,params);

%%
animate(log_x',log_ref',log_u',params);