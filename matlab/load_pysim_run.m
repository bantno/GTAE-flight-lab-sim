function [sigs, t, files] = load_pysim_run(first_file)
%LOAD_PYSIM_RUN  Load a whole run, stitching its log segments together.
%
%   [sigs, t] = load_pysim_run('flightlogs/112326_010204.mat')
%
%   A long run is written as SEGMENTS rather than one growing file, so the sim
%   does not hold the whole flight in RAM (see autosave_seconds in
%   config/sim.toml, and the Dump log button). The segments tile the flight:
%
%       112326_010204.mat       t = 0    .. 300
%       112326_010204_s02.mat   t = 300  .. 600
%       112326_010204_s03.mat   t = 600  .. end
%
%   Each one carries ABSOLUTE sim time, so concatenating them in order
%   reconstructs the run exactly. Pass the FIRST segment (the one with no _sNN
%   suffix); this finds the rest by name, sorts them by their start time, and
%   returns the same [sigs, t] a single log would give.
%
%   Gaps are not silently glued over: if consecutive segments do not meet, it
%   warns and tells you where. That happens if a segment file was deleted or
%   moved, and a quietly-stitched log with a hole in it is worse than a loud
%   one.
%
%   See also LOAD_PYSIM_LOG.

[d, base, ~] = fileparts(first_file);
if isempty(d), d = '.'; end

% Strip a _sNN suffix if the caller passed a later segment by mistake.
stem = regexprep(base, '_s\d+$', '');

listing = dir(fullfile(d, [stem '*.mat']));
keep = false(numel(listing), 1);
for i = 1:numel(listing)
    [~, nm, ~] = fileparts(listing(i).name);
    % the stem itself, or the stem plus _sNN (and an optional _N uniquifier)
    keep(i) = ~isempty(regexp(nm, ['^' regexptranslate('escape', stem) ...
                                   '(_s\d+)?(_\d+)?$'], 'once'));
end
listing = listing(keep);
if isempty(listing)
    error('load_pysim_run:none', 'No segments found for %s in %s', stem, d);
end

% Order by the sim time each segment starts at, not by filename: the _sNN
% suffix is zero padded to 2 and a run with >99 segments would sort wrongly.
paths = fullfile({listing.folder}, {listing.name});
t0 = nan(numel(paths), 1);
for i = 1:numel(paths)
    raw = load(paths{i}, 't');
    if isempty(raw.t)
        t0(i) = inf;            % empty segment sorts last and is dropped below
    else
        t0(i) = raw.t(1);
    end
end
[t0, order] = sort(t0);
paths = paths(order);
paths = paths(isfinite(t0));

t = [];
sigs = struct();
prev_end = [];
for i = 1:numel(paths)
    [s_i, t_i] = load_pysim_log(paths{i});
    if ~isempty(prev_end) && ~isempty(t_i)
        gap = t_i(1) - prev_end;
        % One sample step is the normal join; much more means something is
        % missing between these two files.
        if gap > 4 * median(diff(t_i))
            warning('load_pysim_run:gap', ...
                ['%.2f s missing between %s and the previous segment ' ...
                 '(t = %.2f to %.2f). A segment file is probably absent.'], ...
                gap, listing(order(i)).name, prev_end, t_i(1));
        end
    end
    t = [t; t_i];                                              %#ok<AGROW>
    fn = fieldnames(s_i);
    for k = 1:numel(fn)
        if isfield(sigs, fn{k})
            sigs.(fn{k}) = [sigs.(fn{k}); s_i.(fn{k})];        %#ok<AGROW>
        else
            sigs.(fn{k}) = s_i.(fn{k});
        end
    end
    if ~isempty(t_i), prev_end = t_i(end); end
end

files = paths(:);
fprintf('load_pysim_run: %d segment(s), %d samples, t = %.2f to %.2f s\n', ...
        numel(files), numel(t), t(1), t(end));
end
