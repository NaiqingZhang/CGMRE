function hv = hv2d(F, reference)
% Exact unnormalised rectangular-union area; shared fixed reference.
    if nargin < 2
        reference = [1.05, 0.50];
    end
    F = F(all(F<reference, 2), :);
    F = F(cgmre_mec.nondominated(F), :);
    hv = 0;
    previous = reference(2);
    for j = 1:size(F, 1)
        hv = hv+(reference(1)-F(j, 1))*(previous-F(j, 2));
        previous = F(j, 2);
    end
end
