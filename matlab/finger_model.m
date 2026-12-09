%% finger_model.m - Estimate the finger model on one test and check it on
%                   every test, with or without the exoskeleton
%
% MODEL, in two levels
%   Level 1, finger coupling (needs CapturyLive only):
%       pip = k1 * mcp        dip = k2 * pip
%   Level 2, motor slide to finger (needs CapturyLive and the ESP32):
%       mcp = (s - s0) / r_eff
%   Together they give the full chain the ESP32 will compute:
%       slide s -> mcp -> pip -> dip
%   s     slide position read by the VL6180X on the ESP32 (mm)
%   s0    slide position where the finger is straight (mm)
%   r_eff effective moment arm of the cable (mm per rad)
%   k1,k2 how the joints move together
%   The cable is taken as rigid, so stretch and backlash show up as a loop
%   in the measured points.
%
% PROCEDURE
%   1. The model is estimated on ONE test, the one in paramsFrom.
%   2. That model predicts the angles of EVERY test in tests.
%   3. The error (degrees) says how well one test predicts the others.
%   Level 1 is checked on every test: the measured MCP goes in, PIP and DIP
%   come out. Level 2 is checked only on tests with slide data (exoskeleton
%   tests), and only if the paramsFrom test has slide data too: the
%   measured slide goes in, MCP, PIP and DIP come out.
%   A test without slide data (Captury only, free finger) is recognised by
%   itself; no setting is needed.
%   Examples (tests 1, 2 free finger; tests 3, 4 with the exoskeleton):
%       tests = [1 2];  paramsFrom = 1;   free test 1 predicts free test 2
%       tests = [3 4];  paramsFrom = 3;   exo test 3 predicts exo test 4
%       tests = [1 3];  paramsFrom = 1;   free coupling inside the exoskeleton
%
% DATA: one file per rosbag, tests/test_<number>.csv, plain text, written by
% the ROS node exo_registro/extractor
%   Line 1   phalanx lengths in mm: proximal, middle, distal. Either 3
%            numbers (used for every finger) or 12 numbers (index, middle,
%            ring, pinky).
%   Line 2   column names. Needed: t, finger, s, mcp, pip, dip. Other
%            columns (current, speed, ...) may be there and are ignored.
%   Line 3+  one sample per row, numbers separated by commas:
%              t       time of the sample (s), the same clock for all rows
%              finger  1 = index, 2 = middle, 3 = ring, 4 = pinky
%              s       slide position (mm)             from the ESP32
%              mcp, pip, dip   flexion angles (deg)    from CapturyLive
%            A row holds what that sample has and NaN for the rest: an
%            ESP32 row has s and NaN angles, a Captury row has angles and
%            NaN in s. The script pairs them in time.
%   Example:
%       45.0,25.0,20.0
%       t,finger,s,mcp,pip,dip
%       1796614083.7900,1,NaN,5.2,6.1,3.9
%       1796614083.8120,1,12.4,NaN,NaN,NaN
%   tests/test_0.csv is a synthetic example to try the script. Its index
%   finger was made with k1 = 1.10, k2 = 0.70, r_eff = 20 mm/rad, s0 = 10 mm.
%
% No ROS is needed here. When the model has level 2, it is printed at the
% end in the form the ESP32 will compute.

clearvars; close all; clc;

%% 1. SETTINGS  <-- edit here
% Exoskeleton tests of 2026-12-09, index finger. Tests 3 (no ESP32 data) and
% 5 (7 s, finger barely moved) are left out. In tests 4, 6, 7, 8 the slide
% sensor was plugged into the ESP32 channel of the middle finger while the
% exoskeleton was on the index finger, so the ESP32 rows of fingers 1 and 2
% were swapped in those CSVs to match CapturyLive.
% Free-finger tests: dataFolder ... "tests", "FreeFinger", tests [1 2].
tests       = [4 6 7 8];     % tests to check, for example [1 2]
paramsFrom  = 4;             % test whose model is used for all of them
finger      = "index";       % index | middle | ring | pinky
dataFolder  = fullfile(fileparts(mfilename("fullpath")), "tests");
saveFigures = true;         % true: save each figure as PNG next to the data

lim.minAngleRange = 15;      % deg the finger must move to estimate k1, k2, r_eff
lim.minSlideRange = 5;       % mm the slide must move to estimate r_eff
lim.maxTimeGap    = 0.10;    % s: a slide sample farther than this from a
                             %    Captury sample is not used

%% 2. ESTIMATE THE MODEL ON THE paramsFrom TEST
finger = lower(string(finger));
fingerNames = ["index" "middle" "ring" "pinky"];
assert(ismember(finger, fingerNames), "finger must be index, middle, ring or pinky");
fingerNumber = find(fingerNames == finger);

M = estimateModel(readTest(testFile(dataFolder, paramsFrom), fingerNumber), lim);
assert(isfinite(M.k1) && isfinite(M.k2), "Test %d: the finger moved too little to " + ...
    "estimate k1 and k2. Choose another test in paramsFrom.", paramsFrom);
level2 = isfinite(M.rEff);

fprintf("Model estimated on test %d, %s finger\n", paramsFrom, finger);
fprintf("  level 1   k1 = %.3f   k2 = %.3f\n", M.k1, M.k2);
if level2
    fprintf("  level 2   r_eff = %.2f mm/rad   s0 = %.2f mm\n", M.rEff, M.s0);
else
    fprintf("  level 2   not available: test %d has no usable slide data, so only " + ...
        "level 1 is checked\n", paramsFrom);
end

%% 3. CHECK THE MODEL ON EVERY TEST
nT = numel(tests);
own   = nan(nT, 4);          % each test's own k1, k2, r_eff, s0
errL1 = nan(nT, 2);          % level 1 RMS error (deg): PIP, DIP
errL2 = nan(nT, 3);          % level 2 RMS error (deg): MCP, PIP, DIP
slide = strings(nT, 1);
for i = 1:nT
    n = tests(i);
    T = readTest(testFile(dataFolder, n), fingerNumber);
    P = estimateModel(T, lim);                 % this test's own fit, to compare
    S = pairSamples(T, lim.maxTimeGap);        % slide samples with their angles

    % Level 1: measured MCP in, PIP and DIP out
    pred1 = couplingModel(T.ang(:, 1), M);
    errL1(i, :) = rmsError(T.ang(:, 2:3), pred1(:, 2:3));

    % Level 2: measured slide in, MCP, PIP and DIP out
    if level2 && ~isempty(S.s)
        errL2(i, :) = rmsError(S.th, slideModel(S.s, M));
    end

    own(i, :) = [P.k1, P.k2, P.rEff, P.s0];
    slide(i) = "no";
    if ~isempty(T.tS)
        slide(i) = "yes";
    end

    printTest(n, finger, T, S, P, errL1(i, :), errL2(i, :), paramsFrom, level2);
    fig = plotTest(n, finger, T, S, P, M, paramsFrom, level2);
    if saveFigures
        % hide the zoom/pan toolbar so it does not end up in the PNG
        for ax = findall(fig, "Type", "axes")'
            ax.Toolbar.Visible = "off";
        end
        exportgraphics(fig, fullfile(dataFolder, ...
            sprintf("test_%d_%s_model_from_%d.png", n, finger, paramsFrom)), "Resolution", 200);
    end
end

%% 4. SUMMARY
note = strings(nT, 1);
note(tests(:) == paramsFrom) = "model test";

fprintf("\n%s finger. Each test's own parameters:\n", finger);
disp(table(tests(:), slide, own(:, 1), own(:, 2), own(:, 3), own(:, 4), ...
    'VariableNames', {'test', 'slide_data', 'k1', 'k2', 'r_eff_mm', 's0_mm'}));
if nT > 1
    fprintf("mean   k1 %.3f   k2 %.3f   r_eff %.2f mm/rad   s0 %.2f mm\n", mean(own, 1, "omitnan"));
    fprintf("std    k1 %.3f   k2 %.3f   r_eff %.2f mm/rad   s0 %.2f mm\n", std(own, 0, 1, "omitnan"));
end

fprintf("\nRMS error (deg) of the model estimated on test %d:\n", paramsFrom);
disp(table(tests(:), errL1(:, 1), errL1(:, 2), errL2(:, 1), errL2(:, 2), errL2(:, 3), note, ...
    'VariableNames', {'test', 'L1_pip', 'L1_dip', 'L2_mcp', 'L2_pip', 'L2_dip', 'note'}));
fprintf("L1 = level 1 (measured MCP in).  L2 = level 2 (measured slide in).  " + ...
    "NaN = not checked.\n");

if level2
    fprintf("\nFor the ESP32 (deg, s in mm), model of test %d:\n", paramsFrom);
    fprintf("    mcp = %.4f * (s - %.2f);   pip = %.3f * mcp;   dip = %.3f * pip;\n", ...
        rad2deg(1 / M.rEff), M.s0, M.k1, M.k2);
end

%% ------------------------------------------------------------------------
%  LOCAL FUNCTIONS
%  ------------------------------------------------------------------------

function th = couplingModel(mcp, M)
%COUPLINGMODEL Level 1: joint angles [mcp pip dip] (deg) from the MCP angle (deg).
    mcp = mcp(:);
    th = [mcp, M.k1 * mcp, M.k1 * M.k2 * mcp];
end

function th = slideModel(s, M)
%SLIDEMODEL Levels 2 + 1: joint angles [mcp pip dip] (deg) from the slide (mm).
    th = couplingModel(rad2deg((s(:) - M.s0) / M.rEff), M);
end

function file = testFile(folder, n)
    file = fullfile(folder, sprintf("test_%d.csv", n));
end

function T = readTest(file, fingerNumber)
%READTEST Tables of one finger from a test file (format in the header).
%   T.L   phalanx lengths (mm)
%   T.tA  time (s) and T.ang = [mcp pip dip] (deg) of the Captury samples
%   T.tS  time (s) and T.s (mm) of the slide samples
    assert(isfile(file), "Test file not found: %s", file);
    fid = fopen(file, "r");
    closeFile = onCleanup(@() fclose(fid));
    lengths = str2double(strsplit(strtrim(fgetl(fid)), ','));
    names = lower(strtrim(string(strsplit(strtrim(fgetl(fid)), ','))));
    C = textscan(fid, repmat('%f', 1, numel(names)), 'Delimiter', ',', ...
        'CollectOutput', true, 'EmptyValue', NaN);
    data = C{1};
    if ~feof(fid)
        warning("%s: stopped reading after %d rows, the next row has a field " + ...
            "that is not a number.", file, size(data, 1));
    end

    assert(all(isfinite(lengths)) && ismember(numel(lengths), [3 12]), ...
        "%s: line 1 must have 3 or 12 phalanx lengths (mm).", file);
    if numel(lengths) == 12
        lengths = lengths(3 * (fingerNumber - 1) + (1:3));
    end
    T.L = lengths;

    needed = ["t" "finger" "s" "mcp" "pip" "dip"];
    missing = needed(~ismember(needed, names));
    assert(isempty(missing), "%s: line 2 has no column named %s.", file, strjoin(missing, ", "));
    assert(numel(unique(names)) == numel(names), "%s: a column name is repeated.", file);
    column = @(M, name) M(:, names == name);

    D = data(column(data, "finger") == fingerNumber, :);
    t = column(D, "t");
    hasS = isfinite(t) & isfinite(column(D, "s"));
    hasA = isfinite(t) & isfinite(column(D, "mcp"));

    [T.tS, iu] = unique(t(hasS));               % sorted, no repeated instants
    s = column(D(hasS, :), "s");
    T.s = s(iu);
    [T.tA, iu] = unique(t(hasA));
    A = [column(D(hasA, :), "mcp"), column(D(hasA, :), "pip"), column(D(hasA, :), "dip")];
    T.ang = A(iu, :);
end

function [P, S] = estimateModel(T, lim)
%ESTIMATEMODEL k1, k2, r_eff and s0 of one test; NaN = could not be estimated.
    P = struct("L", T.L, "k1", NaN, "k2", NaN, "rEff", NaN, "s0", NaN);

    % Level 1, from every Captury sample: pip = k1 * mcp, dip = k2 * pip
    P.fit1 = coupling(T.ang(:, 1), T.ang(:, 2), lim.minAngleRange);
    P.fit2 = coupling(T.ang(:, 2), T.ang(:, 3), lim.minAngleRange);
    P.k1 = P.fit1.k;
    P.k2 = P.fit2.k;

    % Level 2: Captury angles at the instants the ESP32 read the distance,
    % then the straight line mcp (deg) = c(1) * s + c(2)
    S = pairSamples(T, lim.maxTimeGap);
    if numel(S.s) >= 10 && max(S.s) - min(S.s) >= lim.minSlideRange ...
            && max(S.th(:, 1)) - min(S.th(:, 1)) >= lim.minAngleRange
        c = polyfit(S.s, S.th(:, 1), 1);
        P.rEff = 1 / deg2rad(c(1));
        P.s0 = -c(2) / c(1);
    end
end

function S = pairSamples(T, maxGap)
%PAIRSAMPLES Captury angles interpolated at the slide instants.
%   S.t (s), S.s (mm), S.th = [mcp pip dip] (deg), one row per slide sample
%   that has a Captury sample closer than maxGap.
    S = struct("t", zeros(0, 1), "s", zeros(0, 1), "th", zeros(0, 3));
    if numel(T.tS) < 2 || numel(T.tA) < 2
        return
    end
    th = interp1(T.tA, T.ang, T.tS, "linear", NaN);
    gap = abs(interp1(T.tA, T.tA, T.tS, "nearest", NaN) - T.tS);
    ok = gap <= maxGap & all(isfinite(th), 2);
    S.t = T.tS(ok);  S.s = T.s(ok);  S.th = th(ok, :);
end

function fit = coupling(x, y, minRange)
%COUPLING Fit y = k*x through the origin; also a free line as a check.
    ok = isfinite(x) & isfinite(y);
    x = x(ok);  y = y(ok);
    fit = struct("k", NaN, "R2", NaN, "slope", NaN, "offset", NaN, "n", numel(x));
    if numel(x) < 10 || max(x) - min(x) < minRange
        return
    end
    fit.k = (x' * y) / (x' * x);
    fit.R2 = 1 - sum((y - fit.k * x).^2) / sum((y - mean(y)).^2);
    c = polyfit(x, y, 1);
    fit.slope = c(1);  fit.offset = c(2);
end

function e = rmsError(measured, model)
%RMSERROR RMS difference per column (deg); NaN if there is nothing to compare.
    e = nan(1, size(model, 2));
    if ~isempty(measured)
        e = sqrt(mean((model - measured).^2, 1, "omitnan"));
    end
end

function printTest(n, finger, T, S, P, e1, e2, paramsFrom, level2)
    if isempty(T.tS)
        kind = "no slide data (free finger)";
    else
        kind = "with slide data (exoskeleton)";
    end
    fprintf("\nTest %d, %s finger: %s\n", n, finger, kind);
    fprintf("  phalanx lengths   %.1f  %.1f  %.1f mm\n", T.L);
    fprintf("  samples           %d Captury, %d slide, %d paired\n", ...
        numel(T.tA), numel(T.tS), numel(S.s));
    fprintf("  this test's own fit:\n");
    printFit("k1 = pip/mcp", P.fit1);
    printFit("k2 = dip/pip", P.fit2);
    if isfinite(P.rEff)
        fprintf("    %-17s %.2f mm/rad, %.2f mm\n", "r_eff, s0", P.rEff, P.s0);
    elseif ~isempty(T.tS)
        fprintf("    %-17s not estimated: too few paired samples, or the slide or " + ...
            "the finger moved too little\n", "r_eff, s0");
    end
    fprintf("  model of test %d, RMS error (deg):\n", paramsFrom);
    fprintf("    level 1, MCP in     PIP %.1f   DIP %.1f\n", e1);
    if all(isfinite(e2))
        fprintf("    level 2, slide in   MCP %.1f   PIP %.1f   DIP %.1f\n", e2);
    elseif isempty(T.tS)
        fprintf("    level 2             not checked: no slide data in this test\n");
    elseif ~level2
        fprintf("    level 2             not checked: test %d has no slide data\n", paramsFrom);
    else
        fprintf("    level 2             not checked: slide and Captury samples do not " + ...
            "overlap in time\n");
    end
end

function printFit(name, fit)
    if isfinite(fit.k)
        fprintf("    %-17s %.3f   (R2 %.3f; free line: slope %.3f, offset %+.1f deg)\n", ...
            name, fit.k, fit.R2, fit.slope, fit.offset);
    else
        fprintf("    %-17s not estimated: the joint moved too little (%d samples)\n", ...
            name, fit.n);
    end
end

function fig = plotTest(n, finger, T, S, P, M, paramsFrom, level2)
%PLOTTEST One figure per test. Top row: level 1. Bottom row: level 2 and the pose.
    col = lines(3);
    joint = ["MCP" "PIP" "DIP"];
    t0 = min([T.tA; T.tS]);

    fig = figure("Name", sprintf("Test %d - %s", n, finger), "Position", [60 60 1500 800]);
    tl = tiledlayout(fig, 2, 3, "TileSpacing", "compact", "Padding", "compact");
    title(tl, sprintf("Test %d, %s finger, model of test %d", n, finger, paramsFrom));

    % Level 1: joint against joint, with the model line
    showOwn = n ~= paramsFrom;
    nexttile(tl);
    plotCoupling(T.ang(:, 1), T.ang(:, 2), M.k1, P.fit1, showOwn, paramsFrom, ...
        "MCP (deg)", "PIP (deg)", "k1");
    nexttile(tl);
    plotCoupling(T.ang(:, 2), T.ang(:, 3), M.k2, P.fit2, showOwn, paramsFrom, ...
        "PIP (deg)", "DIP (deg)", "k2");

    % Level 1 in time: measured MCP in, PIP and DIP predicted
    nexttile(tl);  hold on;  grid on;
    pred1 = couplingModel(T.ang(:, 1), M);
    plot(T.tA - t0, T.ang(:, 1), "-", "Color", col(1, :), "LineWidth", 1.0, ...
        "DisplayName", "MCP measured (input)");
    for j = 2:3
        plot(T.tA - t0, T.ang(:, j), "-", "Color", col(j, :), "LineWidth", 1.2, ...
            "DisplayName", joint(j) + " measured");
        plot(T.tA - t0, pred1(:, j), "--", "Color", col(j, :), "LineWidth", 1.8, ...
            "DisplayName", joint(j) + " model");
    end
    xlabel("Time (s)");  ylabel("Flexion angle (deg)");
    title("Level 1: PIP and DIP from the measured MCP");  legend("Location", "best");

    % Level 2: joint angles against the slide, and in time
    if isempty(T.tS)
        why = "No slide data in this test (free finger)";
    elseif ~level2
        why = string(sprintf("Level 2 not checked: test %d has no slide data", paramsFrom));
    elseif isempty(S.s)
        why = "Slide and Captury samples do not overlap in time";
    else
        why = "";
    end
    if why ~= ""
        nexttile(tl);  emptyTile(why);
        nexttile(tl);  emptyTile(why);
    else
        sGrid = linspace(min(S.s), max(S.s), 100)';
        thGrid = slideModel(sGrid, M);
        thModel = slideModel(S.s, M);

        nexttile(tl);  hold on;  grid on;
        for j = 1:3
            plot(S.s, S.th(:, j), ".", "Color", col(j, :), "MarkerSize", 8, ...
                "DisplayName", joint(j) + " measured");
            plot(sGrid, thGrid(:, j), "-", "Color", col(j, :), "LineWidth", 1.8, ...
                "DisplayName", joint(j) + " model");
        end
        xlabel("Slide position s (mm)");  ylabel("Flexion angle (deg)");
        title("Level 2: joint angles vs slide");  legend("Location", "best");

        nexttile(tl);  hold on;  grid on;
        for j = 1:3
            plot(T.tA - t0, T.ang(:, j), "-", "Color", col(j, :), "LineWidth", 1.2, ...
                "DisplayName", joint(j) + " measured");
            plot(S.t - t0, thModel(:, j), "--", "Color", col(j, :), "LineWidth", 1.8, ...
                "DisplayName", joint(j) + " model");
        end
        xlabel("Time (s)");  ylabel("Flexion angle (deg)");
        title("Level 2: all joints from the measured slide");  legend("Location", "best");
    end

    % Finger pose: this test's lengths, the model's coupling, over the MCP range
    nexttile(tl);  hold on;  grid on;  axis equal;
    plot([-30 0], [0 0], "-", "Color", [0.6 0.6 0.6], "LineWidth", 4, "HandleVisibility", "off");
    mcpMax = max(T.ang(isfinite(T.ang(:, 1)), 1));
    if isempty(mcpMax) || mcpMax <= 0
        mcpMax = 90;
    end
    mcpGrid = linspace(0, mcpMax, 100)';
    thGrid = couplingModel(mcpGrid, M);
    nPose = 6;
    shade = flipud(gray(nPose + 2));
    pick = round(linspace(1, numel(mcpGrid), nPose));
    for i = 1:nPose
        pts = fingerPoints(thGrid(pick(i), :), T.L);
        plot(pts(:, 1), pts(:, 2), "-o", "Color", shade(i + 2, :), "LineWidth", 2, ...
            "MarkerFaceColor", shade(i + 2, :), ...
            "DisplayName", sprintf("MCP = %.0f deg", mcpGrid(pick(i))));
    end
    tip = zeros(numel(mcpGrid), 2);
    for i = 1:numel(mcpGrid)
        pts = fingerPoints(thGrid(i, :), T.L);
        tip(i, :) = pts(end, :);
    end
    plot(tip(:, 1), tip(:, 2), "r:", "LineWidth", 1.5, "DisplayName", "fingertip path");
    legend("Location", "best");
    xlabel("x (mm), along the metacarpal");  ylabel("y (mm), flexion is down");
    title("Finger pose from the model (MCP at the origin)");
end

function plotCoupling(x, y, kModel, ownFit, showOwn, paramsFrom, xName, yName, kName)
%PLOTCOUPLING Measured points, the model line and, for other tests, their own line.
    hold on;  grid on;
    plot(x, y, ".", "Color", [0.5 0.5 0.5], "DisplayName", "measured");
    xl = [0, max([x(isfinite(x)); 1])];
    plot(xl, kModel * xl, "-r", "LineWidth", 1.8, ...
        "DisplayName", sprintf("model (test %d): %s = %.3f", paramsFrom, kName, kModel));
    if showOwn && isfinite(ownFit.k)
        plot(xl, ownFit.k * xl, "--k", "LineWidth", 1.2, ...
            "DisplayName", sprintf("this test alone: %s = %.3f", kName, ownFit.k));
    end
    xlabel(xName);  ylabel(yName);
    title(sprintf("%s vs %s", yName, xName));  legend("Location", "best");
end

function emptyTile(message)
    axis off;
    text(0.5, 0.5, message, "Units", "normalized", "HorizontalAlignment", "center", ...
        "FontSize", 11);
end

function pts = fingerPoints(th, L)
%FINGERPOINTS Planar positions (mm) of MCP, PIP, DIP and tip; MCP at the origin.
    phi = cumsum(deg2rad(th(:)));
    pts = [0 0; cumsum([L(:) .* cos(phi), -L(:) .* sin(phi)], 1)];
end
