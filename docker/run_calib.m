% Headless Octave driver for AutoL2LCalib's MATLAB_VERSION/mainscript.m.
% Usage (from MATLAB_VERSION/):
%   octave-cli --no-gui /opt/docker/run_calib.m <dir_to_dataset/> <dataset_name> <data_type> <out_dir>
% It patches a temporary copy of mainscript.m (dataset path, no `clear all`/`dbstop`,
% keeps the initial pose), runs the unmodified algorithm functions, and writes
% <out_dir>/result.txt (T_01, range offsets, residuals) and PNG figures.
args = argv();
if numel(args) < 4
  error('usage: run_calib.m <dir_to_dataset/> <dataset_name> <data_type> <out_dir>');
end
cfg_dir = args{1}; cfg_name = args{2}; cfg_type = args{3}; cfg_out = args{4};
if cfg_dir(end) ~= '/', cfg_dir = [cfg_dir '/']; end
if ~exist(cfg_out, 'dir'), mkdir(cfg_out); end
pkg load image
ws = warning('off', 'all'); graphics_toolkit('gnuplot'); warning(ws); warning('off', 'Octave:language-extension');
set(0, 'defaultfigurevisible', 'off');

src = fileread('mainscript.m');
src = strrep(src, sprintf('\r\n'), sprintf('\n'));
src = regexprep(src, 'close all; clear all; clc;', 'close all;');
src = regexprep(src, '(?m)^dbstop error', '% dbstop error');
src = regexprep(src, '(?m)^dir_to_dataset\s*=[^\n]*', sprintf('dir_to_dataset = ''%s'';', cfg_dir));
src = regexprep(src, '(?m)^dataset_name\s*=[^\n]*',   sprintf('dataset_name = ''%s'';', cfg_name));
src = regexprep(src, '(?m)^data_type\s*=[^\n]*',      sprintf('data_type = ''%s'';', cfg_type));
src = strrep(src, '[xi_01, T_01] = initialOptimization(R_01, data);', ...
             '[xi_01, T_01] = initialOptimization(R_01, data); T_01_init = T_01;');
src = strrep(src, "addpath('functions/", ["addpath('" pwd "/functions/"]);
run_dir = tempname(); mkdir(run_dir);  % per-run dir: parallel runs must not share the patched copy
patched = fullfile(run_dir, 'mainscript_octave.m');  % temporary copy, upstream file untouched
fid = fopen(patched, 'w'); fwrite(fid, src); fclose(fid);

t_start = tic;
addpath(pwd);  % scr_visualization*.m live next to mainscript.m
run(patched);
elapsed = toc(t_start);

if ~exist('T_01', 'var') || ~isfield(data.l0, 'del_rho0')
  fprintf('[calib] FAILED: no pose estimated\n');
  exit(1);
end

% ---- point-to-plane residuals (m) on the extracted board points ----
% before: initial pose (normal-only optimisation), no range-offset correction,
%         planes fitted on raw points; after: final pose + offsets, refitted planes.
function rms = p2p_rms(Xa, planes_b, T)
  % points of lidar a (cell, 3xN) mapped by T into frame b, distance to planes of b
  d = [];
  for i = 1:numel(Xa)
    Y = T * [Xa{i}; ones(1, size(Xa{i}, 2))];
    p = planes_b{i}; p = p / norm(p(1:3));
    d = [d, p * Y]; %#ok<AGROW>
  end
  rms = sqrt(mean(d.^2));
end
T_10_init = inv(T_01_init); T_10 = inv(T_01);
rms_init = sqrt(mean([p2p_rms(data.l1.X_1_valid, data.l0.plane_0_valid, T_01_init)^2, ...
                      p2p_rms(data.l0.X_0_valid, data.l1.plane_1_valid, T_10_init)^2]));
rms_noff = sqrt(mean([p2p_rms(data.l1.X_1_valid, data.l0.plane_0_valid, T_01)^2, ...
                      p2p_rms(data.l0.X_0_valid, data.l1.plane_1_valid, T_10)^2]));
rms_final = sqrt(mean([p2p_rms(data.l1.X_1_p, data.l0.plane_0_p, T_01)^2, ...
                       p2p_rms(data.l0.X_0_p, data.l1.plane_1_p, T_10)^2]));

eul = @(R) [atan2(R(3,2), R(3,3)), -asin(R(3,1)), atan2(R(2,1), R(1,1))] * 180/pi;
fid = fopen(fullfile(cfg_out, 'result.txt'), 'w');
for f = [1, fid]
  fprintf(f, 'dataset: %s%s (%s)\n', cfg_dir, cfg_name, cfg_type);
  fprintf(f, 'n_data: %d  n_valid: %d\n', data.n_data, data.n_valid_data);
  fprintf(f, 'T_01:\n'); fprintf(f, '  %+.6f %+.6f %+.6f %+.6f\n', T_01');
  fprintf(f, 't_01 [m]: %+.4f %+.4f %+.4f\n', T_01(1:3,4));
  fprintf(f, 'rpy_01 [deg]: %+.3f %+.3f %+.3f\n', eul(T_01(1:3,1:3)));
  fprintf(f, 'del_rho0 [mm]: %s\n', sprintf('%+.1f ', 1000*data.l0.del_rho0));
  fprintf(f, 'del_rho1 [mm]: %s\n', sprintf('%+.1f ', 1000*data.l1.del_rho1));
  fprintf(f, 'rms_p2p_init_no_offset [mm]: %.2f\n', 1000*rms_init);
  fprintf(f, 'rms_p2p_final_pose_no_offset [mm]: %.2f\n', 1000*rms_noff);
  fprintf(f, 'rms_p2p_final_with_offset [mm]: %.2f\n', 1000*rms_final);
  fprintf(f, 'elapsed [s]: %.1f\n', elapsed);
end
fclose(fid);
dlmwrite(fullfile(cfg_out, 'T_01.txt'), T_01, 'delimiter', ' ', 'precision', '%.8f');

% ---- save figures (no display) ----
figs = sort(get(0, 'children'));
for k = 1:numel(figs)
  try
    print(figs(k), fullfile(cfg_out, sprintf('fig_%03d.png', figs(k))), '-dpng', '-r80');
  catch err
    fprintf('[calib] could not save figure %d: %s\n', figs(k), err.message);
  end
end
fprintf('[calib] DONE %s%s in %.1f s\n', cfg_dir, cfg_name, elapsed);
