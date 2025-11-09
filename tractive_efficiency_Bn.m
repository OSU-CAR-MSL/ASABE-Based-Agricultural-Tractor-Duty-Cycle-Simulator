function TE = tractive_efficiency_Bn(Bn, s, opts)
% Tractive efficiency (%) from Bn and slip, with edge anchoring.
%
% TE(s) = TE_pk * exp(-[(max(0,(s_pk-s))/wL)^2 + (max(0,(s-s_pk))/wR)^2])
% wL and wR are SOLVED so that TE matches given values at s_low and s_high.
%
% Inputs
%   Bn   : Brixius mobility number (scalar/array)
%   s    : slip (fraction 0..1 or percent 0..100)
%   opts : (optional) struct with fields:
%          .s_low   (default 1)    anchor slip low,  percent
%          .s_high  (default 45)   anchor slip high, percent
%          .TE_low_ref  (4-vec) TE at s_low for Bn_ref=[20 40 55 80], in %
%          .TE_high_ref (4-vec) TE at s_high for Bn_ref=[20 40 55 80], in %
%
% Output
%   TE   : tractive efficiency in percent
%
% Notes
% - “Ref” arrays below are read from the standard concrete/firm/tilled/soft plot.
% - If you have better site-specific edge values, override TE_low_ref / TE_high_ref.

    % ---- normalize slip to percent
    if any(s(:) > 1), s_pct = s; else, s_pct = 100*s; end
    s_pct = max(0, s_pct);

    % ---- reference Bn anchors (soft→hard)
    Bn_ref  = [20, 40, 55, 80];

    % Peak parameters (from canonical curves)
    TEpk_ref = [52, 63, 79, 92];   % peak TE, percent
    spk_ref  = [18, 12,  8,  6];   % slip at peak, percent

    % ---- edge targets (defaults; override with opts for your data)
    if nargin < 3, opts = struct(); end
    s_low  = getfielddef(opts, 's_low',  1);    
    s_high = getfielddef(opts, 's_high', 50);   

    % TE at the edges, read from the figure (approx.) and used as anchors:
    % soft(20), tilled(40), firm(55), concrete(80)
    TE_low_ref_default  = [40, 47, 50, 75];  % TE at s = s_low
    TE_high_ref_default = [40, 50, 58, 82];  % TE at s = s_high

    TE_low_ref  = getfielddef(opts, 'TE_low_ref',  TE_low_ref_default);   
    TE_high_ref = getfielddef(opts, 'TE_high_ref', TE_high_ref_default);  

    % ---- interpolate TE_pk, s_pk, TE_low, TE_high vs Bn
    TE_pk   = interp1(Bn_ref, TEpk_ref,   Bn, 'pchip', 'extrap');  % %
    s_pk    = interp1(Bn_ref, spk_ref,    Bn, 'pchip', 'extrap');  % %
    TE_low  = interp1(Bn_ref, TE_low_ref, Bn, 'pchip', 'extrap');  % %
    TE_high = interp1(Bn_ref, TE_high_ref,Bn, 'pchip', 'extrap');  % %

    % sanity clamps
    TE_pk   = min(max(TE_pk,  40), 95);
    s_pk    = min(max(s_pk,   3),  25);
    TE_low  = min(max(TE_low, 40), TE_pk-1);   % must be below peak
    TE_high = min(max(TE_high,40), TE_pk-1);

    % ---- solve widths from the boundary conditions
    % Left (s <= s_pk): TE_low = TE_pk * exp(-((s_pk - s_low)/wL)^2)
    % => wL = (s_pk - s_low) / sqrt(-ln(TE_low/TE_pk))
    denomL = max(1e-12, -log(TE_low ./ TE_pk));
    wL     = max(1e-6, (s_pk - s_low) ./ sqrt(denomL));

    % Right (s >= s_pk): TE_high = TE_pk * exp(-((s_high - s_pk)/wR)^2)
    % => wR = (s_high - s_pk) / sqrt(-ln(TE_high/TE_pk))
    denomR = max(1e-12, -log(TE_high ./ TE_pk));
    wR     = max(1e-6, (s_high - s_pk) ./ sqrt(denomR));

    % ---- evaluate asymmetric bell
    left   = max(0, s_pk - s_pct) ./ wL;
    right  = max(0, s_pct - s_pk) ./ wR;
    TE     = TE_pk .* exp( -(left.^2 + right.^2) );

    % Optional: smoothly window outside [s_low, s_high] (prevents tails)
    % logistic tapers so TE ≈ 0.5% at boundaries and unaltered inside
    k = 1.6;  % steepness; increase for sharper cut
    L = 1 ./ (1 + exp(-k*(s_pct - s_low)));
    R = 1 ./ (1 + exp(-k*(s_high - s_pct)));
    TE = TE .* L .* R;

    % bounds & output
    TE = max(0, min(100, TE));
end

function v = getfielddef(s, f, d)
    if isfield(s,f) && ~isempty(s.(f)), v = s.(f); else, v = d; end
end
