% Compare legacy and Tracking V3 world RT poses by frame id.
%
% This script is intentionally self-contained so it can be run manually in
% MATLAB from any current directory:
%
%   run('D:\code\slam-refactor\tools\compare_tracking_v3_world_poses.m')
%
% Preferred inputs:
%   V3 text:     dist/tracking-v3-smoke40/current_v3/TrackingV3WorldPoses.txt
%   V3 csv:      dist/tracking-v3-smoke40/current_v3/TrackingV3WorldPoseDiagnostics.csv
%   Legacy text: dist/tracking-v3-smoke40/legacy_compare/LegacyWorldPoses.txt
%   Legacy csv:  dist/tracking-v3-smoke40/legacy_compare/LegacyWorldPoseDiagnostics.csv
%
% If LegacyWorldPoses.txt is absent, the script falls back to the legacy CSV.
% The comparison is direct world-pose comparison by frameId, with no gauge
% alignment. This matches the old compare_rt_poses.py/m intent for world RTs.

clear; close all; clc;

%% Configuration
scriptPath = mfilename('fullpath');
if isempty(scriptPath)
    scriptDir = pwd;
else
    scriptDir = fileparts(scriptPath);
end
repoRoot = fileparts(scriptDir);

v3Dir = fullfile(repoRoot, 'dist', 'tracking-v3-smoke40', 'current_v3');
legacyDir = fullfile(repoRoot, 'dist', 'tracking-v3-smoke40', 'legacy_compare');

v3TextPath = fullfile(v3Dir, 'TrackingV3WorldPoses.txt');
v3CsvPath = fullfile(v3Dir, 'TrackingV3WorldPoseDiagnostics.csv');
legacyTextPath = fullfile(legacyDir, 'LegacyWorldPoses.txt');
legacyCsvPath = fullfile(legacyDir, 'LegacyWorldPoseDiagnostics.csv');

writeResultCsv = true;
resultCsvPath = fullfile(v3Dir, 'WorldPoseComparison_Legacy_vs_V3_matlab.csv');

directTranslationThresholdMm = 5.0;
directRotationThresholdDeg = 5.0;
relativeTranslationThresholdMm = 5.0;
relativeRotationThresholdDeg = 5.0;

%% Load poses
fprintf('Repo root: %s\n', repoRoot);

[v3Poses, v3Source] = load_pose_set(v3TextPath, v3CsvPath, 'V3');
[legacyPoses, legacySource] = load_pose_set(legacyTextPath, legacyCsvPath, 'Legacy');

fprintf('V3 source:     %s\n', v3Source);
fprintf('Legacy source: %s\n', legacySource);
fprintf('V3 poses:      %d\n', numel(v3Poses.frameIds));
fprintf('Legacy poses:  %d\n', numel(legacyPoses.frameIds));

if isempty(v3Poses.frameIds) || isempty(legacyPoses.frameIds)
    error('Not enough world poses to compare.');
end

[commonFrameIds, legacyIdx, v3Idx] = intersect(legacyPoses.frameIds, v3Poses.frameIds);
commonFrameIds = commonFrameIds(:);

fprintf('Common frame ids: %d\n', numel(commonFrameIds));
if isempty(commonFrameIds)
    error('No common frame ids found between legacy and V3.');
end

%% Accepted / missing accounting from CSVs when available
if exist(legacyCsvPath, 'file') && exist(v3CsvPath, 'file')
    legacyCsvInfo = read_world_pose_csv_status(legacyCsvPath);
    v3CsvInfo = read_world_pose_csv_status(v3CsvPath);
    fprintf('\n=== CSV accepted/missing summary ===\n');
    fprintf('Legacy valid rows: %d, missing rows: %d\n', ...
        numel(legacyCsvInfo.validFrameIds), numel(legacyCsvInfo.missingFrameIds));
    fprintf('V3 valid rows:     %d, missing rows: %d\n', ...
        numel(v3CsvInfo.validFrameIds), numel(v3CsvInfo.missingFrameIds));
    fprintf('Legacy missing frameIds: %s\n', format_id_list(legacyCsvInfo.missingFrameIds));
    fprintf('V3 missing frameIds:     %s\n', format_id_list(v3CsvInfo.missingFrameIds));
    fprintf('Legacy-only valid frameIds: %s\n', ...
        format_id_list(setdiff(legacyCsvInfo.validFrameIds, v3CsvInfo.validFrameIds)));
    fprintf('V3-only valid frameIds:     %s\n', ...
        format_id_list(setdiff(v3CsvInfo.validFrameIds, legacyCsvInfo.validFrameIds)));
else
    legacyCsvInfo = struct();
    v3CsvInfo = struct();
end

%% Direct same-frame world pose comparison
n = numel(commonFrameIds);
legacyT = zeros(n, 3);
v3T = zeros(n, 3);
directTransMm = zeros(n, 1);
directRotDeg = zeros(n, 1);
sourceIndex = nan(n, 1);

for i = 1:n
    L = pose_at(legacyPoses, legacyIdx(i));
    V = pose_at(v3Poses, v3Idx(i));
    legacyT(i, :) = L(1:3, 4)';
    v3T(i, :) = V(1:3, 4)';
    directTransMm(i) = norm(V(1:3, 4) - L(1:3, 4));
    directRotDeg(i) = rotation_angle_deg(L(1:3, 1:3)' * V(1:3, 1:3));
    sourceIndex(i) = lookup_source_index(commonFrameIds(i), legacyPoses, v3Poses);
end

fprintf('\n=== Direct world RT comparison, same frameId ===\n');
print_stats('Translation diff (mm)', directTransMm);
print_stats('Rotation diff (deg)', directRotDeg);

firstDirectBad = find(directTransMm > directTranslationThresholdMm | ...
                      directRotDeg > directRotationThresholdDeg, 1, 'first');
if ~isempty(firstDirectBad)
    fprintf('First direct threshold hit: frameId=%d sourceIndex=%s trans=%.6f mm rot=%.6f deg\n', ...
        commonFrameIds(firstDirectBad), format_number(sourceIndex(firstDirectBad)), ...
        directTransMm(firstDirectBad), directRotDeg(firstDirectBad));
else
    fprintf('No direct threshold hit at %.3f mm / %.3f deg.\n', ...
        directTranslationThresholdMm, directRotationThresholdDeg);
end

[~, worstDirectOrder] = sort(directTransMm, 'descend');
fprintf('\nTop direct translation differences:\n');
for k = 1:min(10, numel(worstDirectOrder))
    i = worstDirectOrder(k);
    fprintf('  frameId=%d sourceIndex=%s trans=%.6f mm rot=%.6f deg\n', ...
        commonFrameIds(i), format_number(sourceIndex(i)), directTransMm(i), directRotDeg(i));
end

%% Relative motion comparison between consecutive common frame ids
pairCount = max(0, n - 1);
pairFrom = zeros(pairCount, 1);
pairTo = zeros(pairCount, 1);
pairSourceIndex = nan(pairCount, 1);
relativeTransMm = zeros(pairCount, 1);
relativeRotDeg = zeros(pairCount, 1);
legacyStepMm = zeros(pairCount, 1);
v3StepMm = zeros(pairCount, 1);

for i = 1:pairCount
    L0 = pose_at(legacyPoses, legacyIdx(i));
    L1 = pose_at(legacyPoses, legacyIdx(i + 1));
    V0 = pose_at(v3Poses, v3Idx(i));
    V1 = pose_at(v3Poses, v3Idx(i + 1));

    dL = inv(L0) * L1; %#ok<MINV>
    dV = inv(V0) * V1; %#ok<MINV>

    pairFrom(i) = commonFrameIds(i);
    pairTo(i) = commonFrameIds(i + 1);
    pairSourceIndex(i) = sourceIndex(i + 1);
    relativeTransMm(i) = norm(dV(1:3, 4) - dL(1:3, 4));
    relativeRotDeg(i) = rotation_angle_deg(dL(1:3, 1:3)' * dV(1:3, 1:3));
    legacyStepMm(i) = norm(dL(1:3, 4));
    v3StepMm(i) = norm(dV(1:3, 4));
end

fprintf('\n=== Relative motion comparison, consecutive common frame ids ===\n');
if pairCount > 0
    print_stats('Relative translation diff (mm)', relativeTransMm);
    print_stats('Relative rotation diff (deg)', relativeRotDeg);
    firstRelBad = find(relativeTransMm > relativeTranslationThresholdMm | ...
                       relativeRotDeg > relativeRotationThresholdDeg, 1, 'first');
    if ~isempty(firstRelBad)
        fprintf('First relative threshold hit: pair=%d->%d sourceIndex=%s relTrans=%.6f mm relRot=%.6f deg legacyStep=%.6f mm v3Step=%.6f mm\n', ...
            pairFrom(firstRelBad), pairTo(firstRelBad), format_number(pairSourceIndex(firstRelBad)), ...
            relativeTransMm(firstRelBad), relativeRotDeg(firstRelBad), ...
            legacyStepMm(firstRelBad), v3StepMm(firstRelBad));
    else
        fprintf('No relative threshold hit at %.3f mm / %.3f deg.\n', ...
            relativeTranslationThresholdMm, relativeRotationThresholdDeg);
    end
else
    fprintf('Not enough common frames for relative comparison.\n');
end

%% Optional CSV output
if writeResultCsv
    directTable = table(commonFrameIds, sourceIndex, ...
        legacyT(:, 1), legacyT(:, 2), legacyT(:, 3), ...
        v3T(:, 1), v3T(:, 2), v3T(:, 3), ...
        directTransMm, directRotDeg, ...
        'VariableNames', {'frameId', 'sourceIndex', ...
        'legacyTx', 'legacyTy', 'legacyTz', ...
        'v3Tx', 'v3Ty', 'v3Tz', ...
        'directTranslationMm', 'directRotationDeg'});
    writetable(directTable, resultCsvPath);
    fprintf('\nWrote per-frame comparison CSV: %s\n', resultCsvPath);
end

%% Plots
figure('Name', 'World RT trajectory comparison', 'Color', 'w');
plot3(legacyT(:, 1), legacyT(:, 2), legacyT(:, 3), 'b.-', ...
    'LineWidth', 1, 'MarkerSize', 8, 'DisplayName', 'Legacy world RT');
hold on; grid on; axis equal;
plot3(v3T(:, 1), v3T(:, 2), v3T(:, 3), 'r.-', ...
    'LineWidth', 1, 'MarkerSize', 8, 'DisplayName', 'Tracking V3 world RT');
plot3(legacyT(1, 1), legacyT(1, 2), legacyT(1, 3), 'bp', ...
    'MarkerSize', 14, 'MarkerFaceColor', 'b', 'DisplayName', 'Legacy start');
plot3(v3T(1, 1), v3T(1, 2), v3T(1, 3), 'rp', ...
    'MarkerSize', 14, 'MarkerFaceColor', 'r', 'DisplayName', 'V3 start');
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title(sprintf('World RT trajectory by common frameId, frames=%d', n));
legend('Location', 'best');
view(3);

figure('Name', 'Direct world RT error by frame', 'Color', 'w');
subplot(2, 1, 1);
plot(commonFrameIds, directTransMm, 'b.-', 'LineWidth', 1, 'MarkerSize', 8);
grid on; xlabel('frameId'); ylabel('translation diff (mm)');
title(sprintf('Direct world translation diff, avg %.3f mm, max %.3f mm', ...
    mean(directTransMm), max(directTransMm)));
yline(directTranslationThresholdMm, 'k--', 'threshold');

subplot(2, 1, 2);
plot(commonFrameIds, directRotDeg, 'r.-', 'LineWidth', 1, 'MarkerSize', 8);
grid on; xlabel('frameId'); ylabel('rotation diff (deg)');
title(sprintf('Direct world rotation diff, avg %.3f deg, max %.3f deg', ...
    mean(directRotDeg), max(directRotDeg)));
yline(directRotationThresholdDeg, 'k--', 'threshold');

if pairCount > 0
    figure('Name', 'Relative motion error by frame pair', 'Color', 'w');
    subplot(2, 1, 1);
    plot(pairTo, relativeTransMm, 'b.-', 'LineWidth', 1, 'MarkerSize', 8);
    grid on; xlabel('to frameId'); ylabel('relative translation diff (mm)');
    title(sprintf('Relative translation diff, avg %.3f mm, max %.3f mm', ...
        mean(relativeTransMm), max(relativeTransMm)));
    yline(relativeTranslationThresholdMm, 'k--', 'threshold');

    subplot(2, 1, 2);
    plot(pairTo, relativeRotDeg, 'r.-', 'LineWidth', 1, 'MarkerSize', 8);
    grid on; xlabel('to frameId'); ylabel('relative rotation diff (deg)');
    title(sprintf('Relative rotation diff, avg %.3f deg, max %.3f deg', ...
        mean(relativeRotDeg), max(relativeRotDeg)));
    yline(relativeRotationThresholdDeg, 'k--', 'threshold');
end

%% Local functions
function [poses, sourcePath] = load_pose_set(textPath, csvPath, label)
    if exist(textPath, 'file')
        poses = parse_rt_text_by_frame_id(textPath);
        sourcePath = textPath;
        if exist(csvPath, 'file')
            poses = merge_source_indices_from_csv(poses, csvPath);
        end
    elseif exist(csvPath, 'file')
        poses = parse_world_pose_csv(csvPath);
        sourcePath = csvPath;
    else
        error('%s pose file not found. Tried:\n  %s\n  %s', label, textPath, csvPath);
    end
end

function poses = merge_source_indices_from_csv(poses, csvPath)
    T = readtable(csvPath);
    csvFrameIds = column_to_double(T.frameId);
    if ~any(strcmp(T.Properties.VariableNames, 'sourceIndex'))
        return;
    end
    csvSourceIndices = column_to_double(T.sourceIndex);
    for i = 1:numel(poses.frameIds)
        idx = find(csvFrameIds == poses.frameIds(i), 1);
        if ~isempty(idx)
            poses.sourceIndices(i) = csvSourceIndices(idx);
        end
    end
end

function poses = parse_rt_text_by_frame_id(filename)
    fid = fopen(filename, 'r');
    if fid == -1
        error('Cannot open file: %s', filename);
    end
    cleaner = onCleanup(@() fclose(fid));

    frameIds = [];
    sourceIndices = [];
    mats = zeros(4, 4, 0);
    currentFrameId = [];
    values = [];

    while ~feof(fid)
        line = fgetl(fid);
        if ~ischar(line)
            break;
        end
        line = strtrim(line);
        if isempty(line)
            continue;
        end

        tokens = regexp(line, '^Frame\s*(-?\d+)\s*:', 'tokens');
        if ~isempty(tokens)
            [frameIds, sourceIndices, mats] = append_text_pose( ...
                frameIds, sourceIndices, mats, currentFrameId, values);
            currentFrameId = str2double(tokens{1}{1});
            values = [];
        else
            nums = sscanf(line, '%f');
            values = [values; nums(:)]; %#ok<AGROW>
        end
    end

    [frameIds, sourceIndices, mats] = append_text_pose( ...
        frameIds, sourceIndices, mats, currentFrameId, values);

    poses = struct('frameIds', frameIds(:), ...
                   'sourceIndices', sourceIndices(:), ...
                   'mats', mats);
end

function [frameIds, sourceIndices, mats] = append_text_pose(frameIds, sourceIndices, mats, frameId, values)
    if isempty(frameId)
        return;
    end
    if numel(values) ~= 12
        warning('Skipping frameId=%d with %d numeric values, expected 12.', frameId, numel(values));
        return;
    end
    M = eye(4);
    M(1:3, 1:3) = reshape(values(1:9), 3, 3)';
    M(1:3, 4) = values(10:12);
    frameIds(end + 1, 1) = frameId; %#ok<AGROW>
    sourceIndices(end + 1, 1) = NaN; %#ok<AGROW>
    mats(:, :, end + 1) = M; %#ok<AGROW>
end

function poses = parse_world_pose_csv(filename)
    T = readtable(filename);
    hasWorldPose = column_to_double(T.hasWorldPose) == 1;
    frameIdsAll = column_to_double(T.frameId);
    frameIds = frameIdsAll(hasWorldPose);

    if any(strcmp(T.Properties.VariableNames, 'sourceIndex'))
        sourceIndicesAll = column_to_double(T.sourceIndex);
        sourceIndices = sourceIndicesAll(hasWorldPose);
    else
        sourceIndices = nan(numel(frameIds), 1);
    end

    mats = zeros(4, 4, numel(frameIds));
    for i = 1:numel(frameIds)
        row = find(hasWorldPose);
        r = row(i);
        M = eye(4);
        M(1, 1) = column_value(T, 'r00', r);
        M(1, 2) = column_value(T, 'r01', r);
        M(1, 3) = column_value(T, 'r02', r);
        M(2, 1) = column_value(T, 'r10', r);
        M(2, 2) = column_value(T, 'r11', r);
        M(2, 3) = column_value(T, 'r12', r);
        M(3, 1) = column_value(T, 'r20', r);
        M(3, 2) = column_value(T, 'r21', r);
        M(3, 3) = column_value(T, 'r22', r);
        M(1:3, 4) = [column_value(T, 'tx', r); ...
                      column_value(T, 'ty', r); ...
                      column_value(T, 'tz', r)];
        mats(:, :, i) = M;
    end

    poses = struct('frameIds', frameIds(:), ...
                   'sourceIndices', sourceIndices(:), ...
                   'mats', mats);
end

function info = read_world_pose_csv_status(filename)
    T = readtable(filename);
    frameIds = column_to_double(T.frameId);
    hasWorldPose = column_to_double(T.hasWorldPose) == 1;
    info = struct();
    info.validFrameIds = frameIds(hasWorldPose);
    info.missingFrameIds = frameIds(~hasWorldPose);
end

function M = pose_at(poses, idx)
    M = poses.mats(:, :, idx);
end

function value = lookup_source_index(frameId, legacyPoses, v3Poses)
    value = NaN;
    idx = find(legacyPoses.frameIds == frameId, 1);
    if ~isempty(idx) && idx <= numel(legacyPoses.sourceIndices)
        value = legacyPoses.sourceIndices(idx);
    end
    if isnan(value)
        idx = find(v3Poses.frameIds == frameId, 1);
        if ~isempty(idx) && idx <= numel(v3Poses.sourceIndices)
            value = v3Poses.sourceIndices(idx);
        end
    end
end

function theta = rotation_angle_deg(R)
    c = (trace(R) - 1.0) / 2.0;
    c = max(-1.0, min(1.0, c));
    theta = acos(c) * 180.0 / pi;
end

function print_stats(name, x)
    if isempty(x)
        fprintf('%s: no data\n', name);
        return;
    end
    fprintf('%s: avg=%.6f median=%.6f p90=%.6f max=%.6f\n', ...
        name, mean(x), median(x), percentile_value(x, 90), max(x));
end

function y = percentile_value(x, pct)
    x = sort(x(:));
    if isempty(x)
        y = NaN;
        return;
    end
    pos = 1 + (numel(x) - 1) * pct / 100.0;
    lo = floor(pos);
    hi = ceil(pos);
    if lo == hi
        y = x(lo);
    else
        y = x(lo) * (hi - pos) + x(hi) * (pos - lo);
    end
end

function nums = column_to_double(col)
    if isnumeric(col)
        nums = double(col);
    elseif iscell(col)
        nums = nan(numel(col), 1);
        for i = 1:numel(col)
            nums(i) = str2double(col{i});
        end
    else
        nums = str2double(string(col));
    end
end

function value = column_value(T, name, row)
    col = T.(name);
    nums = column_to_double(col);
    value = nums(row);
end

function text = format_id_list(ids)
    ids = ids(:)';
    if isempty(ids)
        text = '(none)';
        return;
    end
    parts = cell(1, numel(ids));
    for i = 1:numel(ids)
        parts{i} = sprintf('%d', ids(i));
    end
    text = strjoin(parts, ',');
end

function text = format_number(x)
    if isnan(x)
        text = 'NaN';
    else
        text = sprintf('%.0f', x);
    end
end
