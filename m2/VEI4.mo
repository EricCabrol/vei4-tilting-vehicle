within ;
package VEI4 "M2 : véhicule étroit inclinable à 4 roues, modèle multicorps"
  import SI = Modelica.Units.SI;
  import MB = Modelica.Mechanics.MultiBody;

  model Tyre "Pneu : contact ponctuel sur sol plat z = 0, efforts linéaires saturés"
    import Modelica.Math.Vectors.normalize;
    MB.Interfaces.Frame_a frame_a "Centre roue, axe de roue = y du repère (pas de rotation propre)";
    Modelica.Blocks.Interfaces.RealInput Fx_moteur "Effort longitudinal moteur [N]";
    parameter SI.Length R = 0.25 "Rayon sous charge";
    parameter Real kz(unit = "N/m") = 1.5e5 "Raideur verticale";
    parameter Real dz(unit = "N.s/m") = 500 "Amortissement vertical";
    parameter Real c_alpha = 9.0 "Rigidité de dérive / Fz [1/rad]";
    parameter Real c_gamma = 0.5 "Rigidité de carrossage / Fz [1/rad]";
    parameter Real mu = 0.9 "Adhérence";
    parameter Real crr = 0.010 "Résistance au roulement";
    parameter SI.Velocity v_reg = 1.0 "Régularisation basse vitesse";
    SI.Force Fz "Charge verticale";
    SI.Force Fy "Effort latéral";
    SI.Force Fx "Effort longitudinal";
    SI.Angle alpha "Dérive";
    SI.Angle gamma "Carrossage (> 0 : sommet de roue vers la gauche)";
    Real e_axe[3] "Axe de roue (monde)";
    Real e_long[3] "Direction de roulement (monde, horizontale)";
    Real e_lat[3] "Direction latérale (monde, horizontale)";
    Real e_bas[3] "Du centre roue vers le contact, dans le plan de roue";
    SI.Position r_c[3] "Point de contact";
    SI.Velocity v_c[3] "Vitesse du point matériel au contact";
    SI.AngularVelocity w[3];
    SI.Length pen "Écrasement";
    SI.Force F[3] "Effort sol -> roue (monde)";
  equation
    e_axe = MB.Frames.resolve1(frame_a.R, {0, 1, 0});
    e_long = normalize(cross(e_axe, {0, 0, 1}));
    e_lat = cross({0, 0, 1}, e_long);
    e_bas = cross(e_axe, e_long);
    r_c = frame_a.r_0 + R*e_bas;
    w = MB.Frames.angularVelocity1(frame_a.R);
    v_c = der(frame_a.r_0) + cross(w, R*e_bas);
    pen = -r_c[3];
    Fz = noEvent(if pen > 0 then max(0, kz*pen - dz*v_c[3]) else 0);
    alpha = -atan(v_c*e_lat/max(abs(v_c*e_long), v_reg));
    gamma = -asin(e_axe[3]);
    Fy = mu*Fz*tanh((c_alpha*alpha + c_gamma*gamma)/mu);
    Fx = Fx_moteur - crr*Fz*tanh(v_c*e_long/0.1);
    F = Fx*e_long + Fy*e_lat + Fz*{0, 0, 1};
    frame_a.f = -MB.Frames.resolve2(frame_a.R, F);
    frame_a.t = -MB.Frames.resolve2(frame_a.R, cross(R*e_bas, F));
  end Tyre;

  model WheelCorner "Montant (parallèle à la caisse) + suspension + pivot de direction + roue + pneu"
    parameter SI.Length h_montant "Longueur du montant (entre articulations du parallélogramme)";
    parameter SI.Length z_sup_roue "Hauteur articulation haute au-dessus du centre roue";
    parameter SI.Mass m_montant = 4;
    parameter SI.Mass m_roue = 8;
    parameter SI.Force Fz_ressort "Charge statique reprise par le ressort";
    parameter Real k_susp(unit = "N/m") = 9000;
    parameter Real d_susp(unit = "N.s/m") = 800;
    parameter Real c_alpha = 9.0;
    MB.Interfaces.Frame_a frame_sup "Extrémité de la traverse supérieure";
    Modelica.Mechanics.Rotational.Interfaces.Flange_a axeHaut "Angle montant / traverse (couplé au pivot central)";
    Modelica.Blocks.Interfaces.RealInput delta "Braquage [rad]";
    Modelica.Blocks.Interfaces.RealInput Fx_moteur "[N]";
    Modelica.Blocks.Interfaces.RealOutput Fz "[N]";
    MB.Joints.Revolute jHaut(n = {1, 0, 0}, useAxisFlange = true);
    MB.Parts.Body mMontant(m = m_montant, r_CM = {0, 0, -h_montant/2}, I_11 = 0.05, I_22 = 0.05, I_33 = 0.01, animation = false);
    MB.Parts.FixedTranslation versRoue(r = {0, 0, -z_sup_roue}, animation = false);
    MB.Joints.Prismatic susp(n = {0, 0, 1}, useAxisFlange = true, s(start = 0, fixed = true), v(start = 0, fixed = true));
    Modelica.Mechanics.Translational.Components.SpringDamper ressort(c = k_susp, d = d_susp, s_rel0 = -Fz_ressort/k_susp);
    MB.Joints.Revolute pivot(n = {0, 0, 1}, useAxisFlange = true);
    Modelica.Mechanics.Rotational.Sources.Position braq(exact = false, f_crit = 15);
    MB.Parts.Body roue(m = m_roue, r_CM = {0, 0, 0}, I_11 = 0.15, I_22 = 0.25, I_33 = 0.15, animation = false);
    Tyre pneu(c_alpha = c_alpha);
  equation
    connect(frame_sup, jHaut.frame_a);
    connect(axeHaut, jHaut.axis);
    connect(jHaut.frame_b, mMontant.frame_a);
    connect(jHaut.frame_b, versRoue.frame_a);
    connect(versRoue.frame_b, susp.frame_a);
    connect(ressort.flange_a, susp.support);
    connect(ressort.flange_b, susp.axis);
    connect(susp.frame_b, pivot.frame_a);
    connect(braq.flange, pivot.axis);
    connect(delta, braq.phi_ref);
    connect(pivot.frame_b, roue.frame_a);
    connect(pivot.frame_b, pneu.frame_a);
    connect(Fx_moteur, pneu.Fx_moteur);
    Fz = pneu.Fz;
  end WheelCorner;

  model TiltingAxle "Essieu inclinable à parallélogramme, en structure arborescente.
    La traverse inférieure n'a qu'un rôle cinématique : garder les montants parallèles à la caisse.
     Elle est remplacée par un couplage d'angle idéal (rapport -1) entre le pivot central et chaque
     montant. C'est cinématiquement équivalent, sans perte, et sans boucle fermée (le double
     parallélogramme est hyperstatique). Sa masse est reportée sur la traverse supérieure."
    parameter SI.Length voie = 0.70;
    parameter SI.Length R = 0.25 "Rayon de roue";
    parameter SI.Length z_inf = 0.15 "Pivot traverse inférieure (fictive), au-dessus du sol";
    parameter SI.Length z_sup = 0.40 "Pivot traverse supérieure";
    parameter SI.Mass m_traverse = 3;
    parameter SI.Mass m_montant = 4;
    parameter SI.Mass m_roue = 8;
    parameter SI.Force Fz_ressort "Charge statique par ressort";
    parameter Real c_alpha = 9.0;
    MB.Interfaces.Frame_a frame_a "Caisse, au sol à l'aplomb de l'essieu";
    Modelica.Blocks.Interfaces.RealInput Tt "Couple d'inclinaison (> 0 : caisse vers la gauche) [N.m]";
    Modelica.Blocks.Interfaces.RealInput delta "Braquage [rad]";
    Modelica.Blocks.Interfaces.RealInput Fx_roue "Effort moteur par roue [N]";
    Modelica.Blocks.Interfaces.RealOutput Fz_g "[N]";
    Modelica.Blocks.Interfaces.RealOutput Fz_d "[N]";
    Modelica.Blocks.Interfaces.RealOutput q_incl "Angle traverse / caisse [rad]";
    MB.Parts.FixedTranslation pivSup(r = {0, 0, z_sup}, animation = false);
    MB.Joints.Revolute jSup(n = {1, 0, 0}, useAxisFlange = true, phi(start = 0, fixed = true), w(start = 0, fixed = true));
    MB.Parts.Body traverses(m = 2*m_traverse, r_CM = {0, 0, -(z_sup - z_inf)/2}, I_11 = 2*m_traverse*voie^2/12, I_22 = 0.02, I_33 = 2*m_traverse*voie^2/12, animation = false);
    MB.Parts.FixedTranslation tSupG(r = {0, voie/2, 0}, animation = false);
    MB.Parts.FixedTranslation tSupD(r = {0, -voie/2, 0}, animation = false);
    Modelica.Mechanics.Rotational.Components.IdealGear couplageG(ratio = -1);
    Modelica.Mechanics.Rotational.Components.IdealGear couplageD(ratio = -1);
    Modelica.Mechanics.Rotational.Sources.Torque couple;
    WheelCorner coinG(h_montant = z_sup - z_inf, z_sup_roue = z_sup - R, m_montant = m_montant, m_roue = m_roue, Fz_ressort = Fz_ressort, c_alpha = c_alpha);
    WheelCorner coinD(h_montant = z_sup - z_inf, z_sup_roue = z_sup - R, m_montant = m_montant, m_roue = m_roue, Fz_ressort = Fz_ressort, c_alpha = c_alpha);
  equation
    connect(frame_a, pivSup.frame_a);
    connect(pivSup.frame_b, jSup.frame_a);
    connect(jSup.frame_b, traverses.frame_a);
    connect(jSup.frame_b, tSupG.frame_a);
    connect(jSup.frame_b, tSupD.frame_a);
    connect(tSupG.frame_b, coinG.frame_sup);
    connect(tSupD.frame_b, coinD.frame_sup);
    connect(jSup.axis, couplageG.flange_a);
    connect(couplageG.flange_b, coinG.axeHaut);
    connect(jSup.axis, couplageD.flange_a);
    connect(couplageD.flange_b, coinD.axeHaut);
    connect(Tt, couple.tau);
    connect(couple.flange, jSup.axis);
    connect(delta, coinG.delta);
    connect(delta, coinD.delta);
    connect(Fx_roue, coinG.Fx_moteur);
    connect(Fx_roue, coinD.Fx_moteur);
    Fz_g = coinG.Fz;
    Fz_d = coinD.Fz;
    q_incl = jSup.phi;
  end TiltingAxle;

  model Vehicle "VEI-4 : caisse libre, 2 essieux inclinables, braquage avant, régulation de vitesse"
    inner MB.World world(n = {0, 0, -1}, enableAnimation = false);
    parameter SI.Length a = 1.00 "CdG -> essieu avant";
    parameter SI.Length b = 0.90 "CdG -> essieu arrière";
    parameter SI.Length voie = 0.70;
    parameter SI.Mass m_caisse = 400;
    parameter SI.Length h_caisse = 0.59 "Hauteur CdG caisse (CdG global ~0,55 m)";
    parameter SI.Inertia Ixx = 64;
    parameter SI.Inertia Iyy = 250;
    parameter SI.Inertia Izz = 243;
    parameter SI.Mass m_traverse = 3;
    parameter SI.Mass m_montant = 4;
    parameter SI.Mass m_roue = 8;
    parameter SI.Velocity U0 = 50/3.6 "Vitesse initiale et consigne";
    parameter Real c_alpha_f = 9.0;
    parameter Real c_alpha_r = 11.0;
    final parameter SI.Force Fz_ressort_f = (m_caisse*b/(a + b) + 2*m_traverse + 2*m_montant)*world.g/2;
    final parameter SI.Force Fz_ressort_r = (m_caisse*a/(a + b) + 2*m_traverse + 2*m_montant)*world.g/2;
    Modelica.Blocks.Interfaces.RealInput delta "Braquage roues avant [rad]";
    Modelica.Blocks.Interfaces.RealInput Tt_f "Couple d'inclinaison avant [N.m]";
    Modelica.Blocks.Interfaces.RealInput Tt_r "Couple d'inclinaison arrière [N.m]";
    Modelica.Blocks.Interfaces.RealOutput vx "Vitesse longitudinale [m/s]";
    Modelica.Blocks.Interfaces.RealOutput vy "Vitesse latérale au point de référence au sol [m/s]";
    Modelica.Blocks.Interfaces.RealOutput r "Vitesse de lacet [rad/s]";
    Modelica.Blocks.Interfaces.RealOutput phi "Inclinaison caisse (> 0 : gauche) [rad]";
    Modelica.Blocks.Interfaces.RealOutput p "Vitesse d'inclinaison [rad/s]";
    Modelica.Blocks.Interfaces.RealOutput psi "Cap [rad]";
    Modelica.Blocks.Interfaces.RealOutput X "[m]";
    Modelica.Blocks.Interfaces.RealOutput Y "[m]";
    Modelica.Blocks.Interfaces.RealOutput LTR "Transfert de charge global";
    Modelica.Blocks.Interfaces.RealOutput LTR_f "Transfert de charge avant";
    Modelica.Blocks.Interfaces.RealOutput LTR_r "Transfert de charge arrière";
    Modelica.Blocks.Interfaces.RealOutput Fz_min "Charge de roue minimale [N]";
    Modelica.Blocks.Interfaces.RealOutput a_ress "Accél. latérale ressentie (accéléromètre caisse : efforts pneus / masse) [g]";
    MB.Parts.Body caisse(m = m_caisse, r_CM = {0, 0, h_caisse}, I_11 = Ixx, I_22 = Iyy, I_33 = Izz,
      r_0(start = {0, 0, 0}, each fixed = true), v_0(start = {U0, 0, 0}, each fixed = true),
      angles_fixed = true, w_0_fixed = true, enforceStates = true, useQuaternions = false, sequence_angleStates = {3, 2, 1}, animation = false);
    MB.Parts.FixedTranslation versAV(r = {a, 0, 0}, animation = false);
    MB.Parts.FixedTranslation versAR(r = {-b, 0, 0}, animation = false);
    TiltingAxle av(voie = voie, m_traverse = m_traverse, m_montant = m_montant, m_roue = m_roue, Fz_ressort = Fz_ressort_f, c_alpha = c_alpha_f);
    TiltingAxle ar(voie = voie, m_traverse = m_traverse, m_montant = m_montant, m_roue = m_roue, Fz_ressort = Fz_ressort_r, c_alpha = c_alpha_r);
    parameter SI.Time T_act = 0.005 "Constante de temps des actionneurs d'inclinaison";
    Modelica.Blocks.Continuous.FirstOrder actAV(T = T_act, initType = Modelica.Blocks.Types.Init.InitialState, y_start = 0) "Actionneur d'inclinaison avant";
    Modelica.Blocks.Continuous.FirstOrder actAR(T = T_act, initType = Modelica.Blocks.Types.Init.InitialState, y_start = 0) "Actionneur d'inclinaison arrière";
    Modelica.Blocks.Sources.Constant zero(k = 0);
    Modelica.Blocks.Continuous.PI regVitesse(k = 800, T = 2.0, initType = Modelica.Blocks.Types.Init.InitialState, x_start = 0);
    Real angles[3] "Lacet, tangage, roulis (séquence 3-2-1, lacet continu)";
    Real psi_guide(start = 0, fixed = true) "Cap intégré (dérive lente), sert à dérouler le cap";
    Real psi_brut "Cap dans ]-pi, pi]";
    Real e_x_caisse[3];
    Real e_z_caisse[3];
    Real w_monde[3];
    Real F_pneus[3] "Somme des efforts sol -> roues (monde)";
    final parameter SI.Mass m_totale = m_caisse + 2*(2*m_traverse + 2*m_montant + 2*m_roue);
    Real e_y_caisse[3];
  equation
    connect(caisse.frame_a, versAV.frame_a);
    connect(caisse.frame_a, versAR.frame_a);
    connect(versAV.frame_b, av.frame_a);
    connect(versAR.frame_b, ar.frame_a);
    connect(Tt_f, actAV.u);
    connect(actAV.y, av.Tt);
    connect(Tt_r, actAR.u);
    connect(actAR.y, ar.Tt);
    connect(delta, av.delta);
    connect(zero.y, ar.delta);
    connect(zero.y, av.Fx_roue);
    connect(regVitesse.y, ar.Fx_roue);
    regVitesse.u = U0 - vx;
    // Mesures
    // Angles 3-2-1 calculés depuis les axes de la caisse (solution |tangage| < 90°).
    // axesRotationsAngles(R, {3, 2, 1}) choisit la solution dont le lacet est le plus proche de 0 :
    // au-delà de 90° de cap, elle basculait sur (psi - pi, pi - theta, roulis - pi) et phi sautait
    // de 180°. Le cap est ensuite déroulé grâce au cap intégré psi_guide, pour rester continu.
    e_x_caisse = MB.Frames.resolve1(caisse.frame_a.R, {1, 0, 0});
    e_z_caisse = MB.Frames.resolve1(caisse.frame_a.R, {0, 0, 1});
    psi_brut = atan2(e_x_caisse[2], e_x_caisse[1]);
    der(psi_guide) = r;
    angles[1] = psi_brut + 2*Modelica.Constants.pi*noEvent(floor((psi_guide - psi_brut)/(2*Modelica.Constants.pi) + 0.5));
    angles[2] = asin(-e_x_caisse[3]);
    angles[3] = atan2(e_y_caisse[3], e_z_caisse[3]);
    psi = angles[1];
    phi = -angles[3];
    w_monde = MB.Frames.resolve1(caisse.frame_a.R, caisse.w_a);
    r = w_monde[3];
    p = -caisse.w_a[1];
    vx = caisse.v_0[1]*cos(psi) + caisse.v_0[2]*sin(psi);
    vy = -caisse.v_0[1]*sin(psi) + caisse.v_0[2]*cos(psi);
    X = caisse.r_0[1];
    Y = caisse.r_0[2];
    LTR_f = (av.Fz_d - av.Fz_g)/max(av.Fz_d + av.Fz_g, 1);
    LTR_r = (ar.Fz_d - ar.Fz_g)/max(ar.Fz_d + ar.Fz_g, 1);
    LTR = (av.Fz_d + ar.Fz_d - av.Fz_g - ar.Fz_g)/max(av.Fz_d + ar.Fz_d + av.Fz_g + ar.Fz_g, 1);
    Fz_min = min(min(av.Fz_g, av.Fz_d), min(ar.Fz_g, ar.Fz_d));
    F_pneus = av.coinG.pneu.F + av.coinD.pneu.F + ar.coinG.pneu.F + ar.coinD.pneu.F;
    e_y_caisse = MB.Frames.resolve1(caisse.frame_a.R, {0, 1, 0});
    a_ress = F_pneus*e_y_caisse/(m_totale*world.g);
  end Vehicle;

  model VehicleFMU "Enveloppe d'export FMU : 3 entrées ; mesures lues comme variables internes v.*
    (des sorties déclarées au niveau supérieur font échouer la sélection d'états à l'export FMI d'OpenModelica 1.27)"
    Modelica.Blocks.Interfaces.RealInput delta "Braquage roues avant [rad]";
    Modelica.Blocks.Interfaces.RealInput Tt_f "Couple d'inclinaison avant [N.m]";
    Modelica.Blocks.Interfaces.RealInput Tt_r "Couple d'inclinaison arrière [N.m]";
    Vehicle v;
  equation
    v.delta = delta;
    v.Tt_f = Tt_f;
    v.Tt_r = Tt_r;
  end VehicleFMU;

  package Tests
    model DTC_Sinus "Braquage sinusoïdal, inclinaison asservie par un PD (DTC)"
      parameter Real kp = 36132 "Comme M1 (mode d'inclinaison à 2 Hz)";
      parameter Real kd = 3748;
      parameter SI.Angle delta_amp = 0.02;
      parameter SI.Time t0 = 2.0;
      Vehicle v;
      Real phi_ref;
      Real Tt;
    equation
      v.delta = if time < t0 then 0 else delta_amp*sin(2*Modelica.Constants.pi*0.5*(time - t0));
      phi_ref = atan(v.vx*v.r/9.81);
      Tt = -kp*(v.phi - phi_ref) - kd*v.p;
      v.Tt_f = Tt/2;
      v.Tt_r = Tt/2;
    end DTC_Sinus;
  end Tests;
end VEI4;
