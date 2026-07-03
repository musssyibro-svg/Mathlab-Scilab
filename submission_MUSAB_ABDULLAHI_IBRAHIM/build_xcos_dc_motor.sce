// build_xcos_dc_motor.sce — Builds DC Motor Xcos block diagram, Scilab 2026.1.0
// Run: exec('build_xcos_dc_motor.sce', -1)
// Output: dc_motor.zcos  (block diagram opens in Xcos GUI for verification)
//         Then press  Simulation > Start  to run (Final time = 5 s already set).
//
// If this script aborts with a block-API error, use dc_motor_ode.sce instead.

clear; clc;
loadXcosLibs();
loadScicos();

scs_m = scicos_diagram();
scs_m.props.tf  = 5;       // final simulation time [s]
scs_m.props.tol = [1e-6; 1e-8; 1e-17; 1e-17; 100001; 0; 1];

// ── helpers ──────────────────────────────────────────────────────────────────
function lnk = dl(fb, fp, tb, tp)   // data link
    lnk = scicos_link();
    lnk.from = [fb, fp, 0];
    lnk.to   = [tb, tp, 1];
    lnk.ct   = [1, 1];
endfunction

function lnk = el(fb, fp, tb, tp)   // event (activation) link
    lnk = scicos_link();
    lnk.from = [fb, fp, 0];
    lnk.to   = [tb, tp, 1];
    lnk.ct   = [5, -1];
endfunction
// ─────────────────────────────────────────────────────────────────────────────

// ══════════════════════════════════════════════════════════════════════════════
// BLOCKS  (each appended to scs_m.objs; index tracked in *_idx variable)
// ══════════════════════════════════════════════════════════════════════════════

// ── 1. Voltage source  V = 12 V ──────────────────────────────────────────────
b = CONST_m("define");
b.graphics.orig = [20  290]; b.graphics.sz = [80 40];
b.graphics.exprs = ["12"]; b.model.rpar = [12];
scs_m.objs($+1) = b; V_idx = length(scs_m.objs);

// ── 2. Load-torque step  TL = 0.05 N·m at t = 2.5 s ─────────────────────────
b = STEP_FUNCTION("define");
b.graphics.orig = [480 160]; b.graphics.sz = [80 40];
b.graphics.exprs = ["2.5"; "0"; "0.05"];
b.model.rpar = [2.5; 0; 0.05];
scs_m.objs($+1) = b; TL_idx = length(scs_m.objs);

// ── 3. Electrical summer  SumE : V − R·i − Ke·ω ─────────────────────────────
b = BIGSOM_f("define");
b.graphics.orig = [140 265]; b.graphics.sz = [50 70];
b.graphics.exprs = ["1;-1;-1"]; b.model.rpar = [1;-1;-1];
scs_m.objs($+1) = b; SumE_idx = length(scs_m.objs);

// ── 4. Gain  1/L = 2000 ──────────────────────────────────────────────────────
b = GAINBLK_f("define");
b.graphics.orig = [230 275]; b.graphics.sz = [60 40];
b.graphics.exprs = ["2000"]; b.model.rpar = [2000];
scs_m.objs($+1) = b; InvL_idx = length(scs_m.objs);

// ── 5. Integrator → current  i ───────────────────────────────────────────────
b = INTEGRAL_f("define");
b.graphics.orig = [330 275]; b.graphics.sz = [60 40];
b.graphics.exprs = ["0"]; b.model.rpar = [0];
scs_m.objs($+1) = b; IntI_idx = length(scs_m.objs);

// ── 6. Gain  Kt = 0.05 ───────────────────────────────────────────────────────
b = GAINBLK_f("define");
b.graphics.orig = [430 275]; b.graphics.sz = [60 40];
b.graphics.exprs = ["0.05"]; b.model.rpar = [0.05];
scs_m.objs($+1) = b; Kt_idx = length(scs_m.objs);

// ── 7. Mechanical summer  SumM : Kt·i − b·ω − TL ───────────────────────────
b = BIGSOM_f("define");
b.graphics.orig = [530 265]; b.graphics.sz = [50 70];
b.graphics.exprs = ["1;-1;-1"]; b.model.rpar = [1;-1;-1];
scs_m.objs($+1) = b; SumM_idx = length(scs_m.objs);

// ── 8. Gain  1/J = 1000 ──────────────────────────────────────────────────────
b = GAINBLK_f("define");
b.graphics.orig = [620 275]; b.graphics.sz = [60 40];
b.graphics.exprs = ["1000"]; b.model.rpar = [1000];
scs_m.objs($+1) = b; InvJ_idx = length(scs_m.objs);

// ── 9. Integrator → speed  ω ─────────────────────────────────────────────────
b = INTEGRAL_f("define");
b.graphics.orig = [720 275]; b.graphics.sz = [60 40];
b.graphics.exprs = ["0"]; b.model.rpar = [0];
scs_m.objs($+1) = b; IntW_idx = length(scs_m.objs);

// ── 10. Gain  R = 2 Ω  (feedback  i → SumE) ─────────────────────────────────
b = GAINBLK_f("define");
b.graphics.orig = [330 190]; b.graphics.sz = [60 40];
b.graphics.exprs = ["2"]; b.model.rpar = [2];
scs_m.objs($+1) = b; R_idx = length(scs_m.objs);

// ── 11. Gain  Ke = 0.05  (back-EMF feedback  ω → SumE) ──────────────────────
b = GAINBLK_f("define");
b.graphics.orig = [330 110]; b.graphics.sz = [60 40];
b.graphics.exprs = ["0.05"]; b.model.rpar = [0.05];
scs_m.objs($+1) = b; Ke_idx = length(scs_m.objs);

// ── 12. Gain  b = 1e-4  (friction feedback  ω → SumM) ───────────────────────
b = GAINBLK_f("define");
b.graphics.orig = [620 190]; b.graphics.sz = [60 40];
b.graphics.exprs = ["0.0001"]; b.model.rpar = [1e-4];
scs_m.objs($+1) = b; bG_idx = length(scs_m.objs);

// ── 13. Scope — shaft speed  ω  (Ymin=0, Ymax=250) ──────────────────────────
b = CSCOPE("define");
b.graphics.orig = [820 275]; b.graphics.sz = [80 40];
b.graphics.exprs = ["0.001"; "0"; "0"; "250"; "2"; "0"; "-1"];
b.model.rpar     = [0.001; 0; 0; 250; 2];
scs_m.objs($+1) = b; ScopeW_idx = length(scs_m.objs);

// ── 14. Scope — armature current  i  (Ymin=0, Ymax=7) ───────────────────────
b = CSCOPE("define");
b.graphics.orig = [820 190]; b.graphics.sz = [80 40];
b.graphics.exprs = ["0.001"; "0"; "0"; "7"; "2"; "0"; "-1"];
b.model.rpar     = [0.001; 0; 0; 7; 2];
scs_m.objs($+1) = b; ScopeI_idx = length(scs_m.objs);

// ── 15. Clock (activation source for scopes) ─────────────────────────────────
b = CLOCK_c("define");
b.graphics.orig = [820 380]; b.graphics.sz = [60 40];
b.graphics.exprs = ["0.001"; "0"];
b.model.rpar = [0.001; 0];
scs_m.objs($+1) = b; Clock_idx = length(scs_m.objs);

// ══════════════════════════════════════════════════════════════════════════════
// DATA LINKS
// ══════════════════════════════════════════════════════════════════════════════

// Forward electrical path:  V → SumE → 1/L → ∫ → i
scs_m.objs($+1) = dl(V_idx,    1, SumE_idx, 1);
scs_m.objs($+1) = dl(SumE_idx, 1, InvL_idx, 1);
scs_m.objs($+1) = dl(InvL_idx, 1, IntI_idx, 1);

// Forward mechanical path:  i → Kt → SumM → 1/J → ∫ → ω
scs_m.objs($+1) = dl(IntI_idx, 1, Kt_idx,   1);
scs_m.objs($+1) = dl(Kt_idx,   1, SumM_idx, 1);
scs_m.objs($+1) = dl(SumM_idx, 1, InvJ_idx, 1);
scs_m.objs($+1) = dl(InvJ_idx, 1, IntW_idx, 1);

// Feedback — i → R → SumE input 2
scs_m.objs($+1) = dl(IntI_idx, 1, R_idx,    1);
scs_m.objs($+1) = dl(R_idx,    1, SumE_idx, 2);

// Feedback — ω → Ke → SumE input 3  (back-EMF)
scs_m.objs($+1) = dl(IntW_idx, 1, Ke_idx,   1);
scs_m.objs($+1) = dl(Ke_idx,   1, SumE_idx, 3);

// Feedback — ω → b → SumM input 2  (friction)
scs_m.objs($+1) = dl(IntW_idx, 1, bG_idx,   1);
scs_m.objs($+1) = dl(bG_idx,   1, SumM_idx, 2);

// Load torque → SumM input 3
scs_m.objs($+1) = dl(TL_idx,   1, SumM_idx, 3);

// Outputs to scopes
scs_m.objs($+1) = dl(IntW_idx, 1, ScopeW_idx, 1);   // ω → speed scope
scs_m.objs($+1) = dl(IntI_idx, 1, ScopeI_idx, 1);   // i → current scope

// ══════════════════════════════════════════════════════════════════════════════
// EVENT LINKS  (clock → scope activation)
// ══════════════════════════════════════════════════════════════════════════════
scs_m.objs($+1) = el(Clock_idx, 1, ScopeW_idx, 1);
scs_m.objs($+1) = el(Clock_idx, 1, ScopeI_idx, 1);

// ══════════════════════════════════════════════════════════════════════════════
// SAVE  →  dc_motor.zcos
// ══════════════════════════════════════════════════════════════════════════════
xcosDiagramToScilab("dc_motor.zcos", scs_m);
mprintf('\ndc_motor.zcos saved successfully.\n');
mprintf('Opening Xcos — verify wiring, then: Simulation > Setup (Final time = 5) > Start\n');
xcos("dc_motor.zcos");
