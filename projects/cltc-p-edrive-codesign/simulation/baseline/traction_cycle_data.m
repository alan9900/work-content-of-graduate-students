function drive = traction_cycle_data(cycle,repeats)
%TRACTION_CYCLE_DATA Load a one-second speed trace as [seconds, km/h].
arguments
    cycle (1,1) string {mustBeMember(cycle,["UDDS","HWFET","CLTC-P"])} = "UDDS"
    repeats (1,1) double {mustBeInteger,mustBePositive} = 1
end
root = fileparts(mfilename('fullpath'));
headerLines = 2;
toKph = 1.609344;
switch cycle
    case "UDDS"
        name = "uddscol.txt";
    case "HWFET"
        name = "hwycol.txt";
    case "CLTC-P"
        name = "cltc-p.csv";
        headerLines = 1;
        toKph = 1;
end
data = readmatrix(fullfile(root,'data',name),'FileType','text','NumHeaderLines',headerLines);
assert(size(data,2) == 2 && all(isfinite(data),'all') && data(1,1) == 0 && ...
    all(diff(data(:,1)) == 1) && all(data(:,2) >= 0),'Invalid speed trace for %s.',cycle);
data(:,2) = data(:,2) * toKph;
drive = zeros((size(data,1)-1)*repeats+1,2);
drive(1,:) = data(1,:);
for k = 1:repeats
    rows = (k-1)*(size(data,1)-1)+(2:size(data,1));
    drive(rows,:) = data(2:end,:) + [(k-1)*data(end,1) 0];
end
end
