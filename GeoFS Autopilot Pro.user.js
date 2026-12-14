// ==UserScript==
// @name         GeoFS Autopilot Pro
// @namespace    https://github.com/bpleeman
// @version      1.9.7
// @description  Native GeoFS autopilot panel that is always visible and editable, LOC/GS buttons in the same UI style (LOC 30 NM, GS 15 NM within 8° of the runway axis), NAV button = flight-plan waypoints only, full joystick/throttle/pedal override while the AP is engaged. Values only change when you change them (or LOC/GS: heading and V/S).
// @match        https://*.geo-fs.com/geofs.php*
// @grant        none
// @run-at       document-idle
// ==/UserScript==
// Changelog
// v1.9.7: trim is never part of the AP override (S.apVals): the AP may still trim, but your trim (Trim Override) is not written over it after every controls update (fix from the Flight Controls session)
// v1.9.6: AP disconnect always goes through first (nothing of the script can block it); an engage within 1.5 s after a disconnect is ignored (button firing twice); AP going off by other means is cleaned up too
// v1.9.5: smooth step climbs: V/S builds up to +1000 fpm in ~30 s and eases off before the new level (no jump)
// v1.9.4: NAV flies FMS-style fly-by turns: ~25° bank (rate one at most), turn starts exactly R*tan(turn/2) before the waypoint and goes straight to the new course, so short legs keep their straight part (SIDs like VOLLA 3V)
// v1.9.3: GS from below captures earlier (500 ft below), stays level and blends onto the path without getting above it; once on the path never more than 250 fpm steeper than the path (no diving)
// v1.9.2: gradual GS capture: from below it stays level until the path comes down, and the first 20 s the V/S changes at most 70 fpm/s (no push-over jolt)
// v1.9.1: BANK pad next to STEP (like Boeing's bank angle knob): AUTO / 10 / 15 / 20 / 25 / 30° max bank for HDG turns; click = next, right-click = previous; remembered
// v1.9.0: turns are flown at the real turn RATE (measured), not at a fixed bank: GeoFS turns many heavies only ~half as fast as their bank suggests, which made very wide turns. The turn-rate factor is learnt per aircraft and remembered; NAV and LOC planning use it too. Max bank 30° (or the aircraft's max)
// v1.8.9: steady bank in turns (no more pumping between ~8° and 18°: bank limit without fast feedback); fixed 'SYNC before initialization' warning at start
// v1.8.8: NAV starts turns slightly earlier (plans at 93% of the bank) - better a bit early than overshooting
// v1.8.7: less bank at high altitude (buffet margin): HDG/NAV bank limited from FL250 down to 15° at FL350; NAV turn anticipation uses the same bank
// v1.8.6: airliner-style turns - HDG/NAV turns at half standard rate (~14° bank at 180 kts, max 25°) with a gentle roll-in (25° once LOC is armed/captured); NAV turn anticipation uses the same bank
// v1.8.5: bank limit (max 25° or the aircraft's max) - big heading changes no longer give steep, tight turns
// v1.8.4: STEP locks V/S at +1000 and only climbs to higher flight-plan ALTs; flight-plan ALT/SPD never get into the AP (also on direct-to)
// v1.8.3: STEP reads the waypoint's ALT from the flight plan itself when NAV makes it active (GeoFS never sends it)
// v1.8.2: STEP pad - optional step climbs from the flight-plan ALT (climbs only, +1000 fpm); off = values stay notes
// v1.8.1: fix LOC switching back to the selected heading every few seconds (selected heading only used once and only if it converges; re-align at most once a minute; steadier cross-track rate)
// v1.8.0: LOC in a turn keeps turning to the selected heading and holds it until turn-in; flight-plan ALT/SPD/V/S are notes only
// v1.7.9: NAV direct-to stays a true direct until the aircraft points at the waypoint; leg join damped (no S-curves)
// v1.7.8: knots<->mach conversion; V/S alone decides climb/descent (V/S 0 = hold, ALT = level-off only, no sign flips); gentle V/S changes above FL100 AGL
// v1.7.7: NAV turn anticipation on by default (big turns at high speed start early enough to roll out on the next leg)
// v1.7.6: NAV follows the line between waypoints (direct-to = leg from the present position), waypoints sequence on along-track distance
// v1.7.5: LOC join damped (cross-track rate, 12 s look-ahead): overshoot after the turn-in roughly halved or less
// v1.7.4: NAV lead-turn - next waypoint at max(0.8 NM, 15 s at ground speed) before the active one (+ behind-safety)

(function () {
    'use strict';

    // ------------------------------------------------------------ settings
    const CFG = {
        LOC_RANGE_NM: 30,          // localizer usable range
        LOC_CAPTURE_MAX_DEV: 45,   // LOC captures anywhere within this angle from the runway axis (inside the range)
        LOC_CAPTURE_MAX_HDG: 120,  // ... as long as you are not flying away from the runway
        LOC_K: 50,                 // intercept angle (deg) per NM of cross-track error
        LOC_KEEP_SELECTED_HDG: true, // LOC pressed during a turn: finish the turn to the selected heading, hold it until turn-in
        LOC_TD: 12,                // damping: cross-track error is predicted this many seconds ahead (no overshoot)
        LOC_MIN_INTERCEPT: 8,      // below this intercept angle LOC just tracks instead of holding the heading
        LOC_TURN_BANK_FRAC: 0.72,  // the turn-in is planned at this fraction of the max bank angle (margin to tighten if late)
        LOC_MIN_BANK: 10,          // during the turn the bank adapts between this and the max bank (wind, early/late start)
        LOC_LEAD_LAG_S: 6,         // extra lead for the autopilot's roll-in time (starts the turn a bit earlier)
        LOC_RESYNC_NM: 10,         // inside this distance LOC silently re-aligns itself if it stops converging
        LOC_MAX_INTERCEPT: 35,     // max intercept angle
        LOC_MIN_JOIN_NM: 8,        // only keep the current heading if it meets the centreline at least this far before the ILS
        GS_RANGE_NM: 15,           // glideslope usable range ...
        GS_MAX_ANGLE: 8,           // ... when within this many degrees of the runway axis
        GS_CAPTURE_BELOW_FT: 500,  // captures when you are at most this far below the glide path (then it stays level until the path comes down) ...
        GS_CAPTURE_ABOVE_FT: 1500, // ... or at most this far above it (then it descends to the path)
        GS_GAIN: 1.6,              // ft/min of extra V/S per ft of glide path error
        GS_SMOOTH_S: 1.2,          // V/S command smoothing time constant (s)
        GS_SLEW_FPM_S: 400,        // max change of the V/S command per second
        GS_VS_MIN: -2500,
        GS_VS_MAX: 0,
        GS_GAIN_BELOW: 3.5,        // below the path: stronger, so it stays level until the path comes down to it (like a real GS capture from below)
        GS_CAPTURE_S: 20,          // the first seconds after capture ...
        GS_CAPTURE_SLEW_FPM_S: 70, // ... the V/S may change at most this fast (no sudden push-over), unless more is needed to not end up above the path
        GS_MAX_STEEPER_FPM: 250,   // once on the path: never descend more than this much steeper than the path itself (no diving)              // never climb on the glideslope: too low = hold altitude until the path comes down
        AP_REENGAGE_BLOCK_S: 1.5,  // an AP engage this soon after a disconnect is ignored (a button that fires twice)
        STEP_CLIMB_VS: 1000,
        STEP_EASE_FPM_S: 30,       // step climbs: the V/S builds up / eases off at about this many fpm per second (~30 s to 1000 fpm)       // STEP pad on: climb to a higher flight-plan ALT at this V/S (descents stay yours)
        FP_VALUES_ARE_NOTES: true, // ALT / SPD / V/S entered in the GeoFS flight plan are not applied to the AP
        DISARM_ON_DISCONNECT_NM: 5,// AP disconnect closer than this to the ILS -> LOC/GS switch off
        DEFAULT_SLOPE_DEG: 3,
        NAVAID_ELEV_IS_METERS: true,
        LNAV_LEAD_S: 15,           // lead-turn: switch to the next waypoint this many seconds (at ground speed) before it...
        LNAV_LEAD_MIN_NM: 0.8,     // ...but at least this far out
        LNAV_BEHIND_SAFETY: true,  // waypoint passed abeam (along the leg) -> switch too, so it never circles a missed waypoint
        LNAV_TURN_ANTICIPATION: true,  // also start big turns early enough to roll out on the next leg (lead >= R x tan(turn/2))
        LNAV_LEG_TRACKING: true,   // follow the line between the waypoints (not just straight at the active one)
        LNAV_LOOKAHEAD_S: 30,      // cross-track correction: aim at a point this many seconds ahead on the leg...
        LNAV_LOOKAHEAD_MIN_NM: 0.8,// ...at least this far
        LNAV_MAX_INTERCEPT: 45,    // max angle to rejoin the leg
        LNAV_BANK_FRAC: 0.95,      // turn radius for turn anticipation uses this fraction of the max bank
        PRIME_PIDS: true,          // on engage: start GeoFS's pitch regulators from the current attitude/elevator (no leftover pull)
        // GeoFS's own pitch regulators are far too weak for some aircraft (slow, oscillating V/S).
        // Tuned live on the Concorde: elevator loop stronger, V/S -> pitch loop calmer.
        PITCH_TUNE_AIRCRAFT: [],   // (old Concorde tuning of GeoFS's PIDs - not used any more, the Concorde has its own pitch control)
        PITCH_TUNE: { elevKp: 0.03, elevKi: 0.005, vsKp: 0.004 },
        ALT_CAPTURE_DECEL: 35,     // altitude capture: V/S is reduced at most this fast (ft/min per second) -> smooth level-off
        VS_SLEW: 200,
        ALT_HOLD_VS: 500,          // V/S 0 = altitude hold: corrections back to the held altitude at most this fast
        VS_SMOOTH_FROM_AGL: 8000,  // above this height (AGL) V/S changes are made gentler...
        VS_SMOOTH_FULL_AGL: 10000, // ...fully gentle above this (FL100 AGL); below 8000 ft AGL as before (take-off!)
        VS_SMOOTH_SLEW: 80,        // ft/min per second for V/S changes when fully gentle
        ALT_HOLD_GAIN: 7,          // Concorde mode: ft/min per ft off the selected altitude near it (was 4: faster corrections)              // commanded V/S never jumps: max change in ft/min per second
        PITCH_GUARD: false,        // emergency elevator takeover when the GeoFS AP loses pitch control (fights GeoFS, off by default)
        PG_VS_ERR: 1500,           // ... when V/S is this far (ft/min) from the target ...
        PG_PITCH_MARGIN: 5,        // ... or the nose is this many degrees past the aircraft's pitch limits ...
        PG_TRIGGER_S: 1.5,         // ... for this long
        PG_KP: 0.03,               // elevator per degree of pitch error
        PG_KI: 0.01,               // elevator per degree·second (finds the trim)
        PG_KD: 0.02,               // elevator per degree/second of pitch rate (damping)
        PG_RATE: 0.8,              // max elevator change per second
        PG_CAPTURE: 2.5,           // altitude capture: target V/S = ft to go x this (ft/min), smooth level-off
        ENGAGE_BLEND: false,       // (v1.4.9 attempt, replaced by OWN_PITCH)
        // ---- own pitch control (v1.5.1): the script flies the elevator itself for V/S, ALT and GS;
        //      GeoFS keeps doing heading/bank and throttle. Tuned on a model fitted to logged Concorde data.
        OWN_PITCH: true,
        // ---- sensitivity (all aircraft): GeoFS's own AP gains x this, outputs move smoothly (no abrupt corrections)
        SENS_PITCH: 1.4,           // V/S -> pitch loop (classic mode)
        SENS_ELEV: 1.0,            // pitch -> elevator loop (classic mode): faster correction of pitch disturbances (flaps, gear)
        // per aircraft (name contains, lower case): elevator loop x this instead of SENS_ELEV.
        // Measured live on 26-27 Nov 2026 (flaps/gear, V/S steps, alt capture, turns) - see the tuning report.
        SENS_ELEV_AIRCRAFT: {
            '737': 3, 'a380': 1.5, 'a350': 2, '777': 2, 'dc-10': 1, 'dc-3': 2, 'dhc6': 2, 'dhc-2': 0.6, 'pc-7': 2,
            'phenom': 2, 'f-16': 1, 'f/a-18': 2, 'su-35': 2, 'rafale': 2, 'baron': 1, 'cessna 172': 1, 'cessna 152': 1,
            'pa-28': 1, 'cub': 1,
        },
        SENS_PITCH_AIRCRAFT: {},   // per aircraft (name contains): V/S -> pitch loop x this instead of SENS_PITCH
        SENS_ROLL: 1.4,            // heading -> bank loop (all aircraft)
        SENS_AILERON: 1.2,         // bank -> aileron loop (all aircraft)
        SMOOTH_PITCH_RATE: 0,      // 0 = elevator not rate limited (limiting GeoFS's elevator loop made it unstable in tests)
        SMOOTH_ROLL_RATE: 0.8,     // ailerons move at most this much per second
        // see-saw guard (v1.7): only a real oscillation counts - at least GUARD_EXTREMES turning points within GUARD_WINDOW_S,
        // each swing >= GUARD_AMP x (the axis factor), period 0.5-3.3 s, and nothing changed (targets, engage, flaps,
        // gear) in the last GUARD_QUIET_S (half-periods 0.25-5 s). Then that axis is softened by GUARD_STEP (never below GUARD_FLOOR x its factor).
        GUARD: true,
        GUARD_AMP: 0.05,           // x sqrt(axis factor): a stronger axis may move more before it counts as see-saw
        GUARD_EXTREMES: 6,
        GUARD_WINDOW_S: 20,
        GUARD_QUIET_S: 5,
        GUARD_STEP: 0.15,
        GUARD_FLOOR: 0.5,
        GUARD_COOLDOWN_S: 6,
        GUARD_RECOVER_AFTER_S: 40,
        CONCORDE_MODE: ['concorde'],   // aircraft (name contains) that get the Concorde mode: own pitch control, PID priming,
                                       // smooth V/S capture. All others fly GeoFS's own pitch logic, as before the Concorde work.
        OP_KQ: { concorde: 50, default: 50 },   // pitch rate (deg/s) per unit elevator at 220 kts (learnt in flight)
        OP_LEARN: true,            // learn that pitch response per aircraft while flying (stored in this browser)
        OP_VS_GAIN: 1.5,           // V/S error -> pitch: 1.0 = the pitch change that geometrically gives that V/S
        OP_VS_I: 0.2,              // how fast the pitch for a V/S is learnt (per s)
        OP_PITCH_RATE: 2.5,        // pitch target changes at most this many deg/s
        OP_T_PITCH: 0.8,           // pitch error -> pitch rate: rate = error / this (s)
        OP_Q_MAX: 3,               // commanded pitch rate is limited to this (deg/s)
        OP_KPQ: 1.0,               // pitch-rate loop gain
        OP_KIQ: 2.0,               // trim learning in the pitch-rate loop (per s)
        OP_ARREST_S: 0.2,          // on engage your pitch rate is taken over and faded out over this time
        OP_RATE: 1.0,              // elevator moves at most this much per second
        OP_Q_FILTER_S: 0.15,       // smoothing of the measured pitch rate
        OP_GUARD_ON: 0.008,        // oscillation guard: elevator see-sawing above this (rms) -> gains are lowered
        OP_GUARD_OFF: 0.003,       // ...and slowly raised again below this
        OP_GUARD_MAX: 6,           // gains are never lowered more than this factor
        OP_GUARD_RATE: 0.5,        // how fast the gains are lowered while it see-saws (per s)
        OP_GUARD_AFTER_S: 10,      // the guard is not active in the first seconds after engaging (take-over moves the yoke)
        ENGAGE_MATCH_FRAMES: 8,    // frames used to match the elevator PID to your stick
        BANK_LIMIT: true,          // never bank more than MAX_BANK_DEG (or the aircraft's own max, if lower)
        MAX_BANK_DEG: 30,          // never more bank than this (or the aircraft's own max); also the limit while LOC is armed/captured
        NAV_TURN_RATE_DEG_S: 3,    // NAV (flight plan) turns: like an FMS, up to rate one ...
        NAV_TURN_BANK: 25,
        NAV_ROLL_RATE_DEG_S: 5,    // NAV rolls into its turns a bit quicker than HDG (a fly-by turn has to start on time)         // ... at most this bank (an Airbus/Boeing in NAV/LNAV turns at ~25°, max 30° to catch up)
        TURN_RATE_DEG_S: 1.8,      // HDG and NAV turns: about 60% of a standard-rate turn, like ATC vectors (~17° bank at 200 kts)
        TURN_BANK_HIGH_FROM_FT: 25000, // above this altitude the HDG/NAV bank is reduced (buffet margin, like real airliners)...
        TURN_BANK_HIGH_FULL_FT: 35000, // ...down to TURN_BANK_HIGH at this altitude and above
        TURN_BANK_HIGH: 15,
        TURN_SETTLE_S: 7,          // HDG/NAV: the last part of a turn settles on the new heading in about this many seconds
        TURN_BANK_MIN: 10,         // ...the bank that gives that rate, but never less than this (slow) or more than MAX_BANK_DEG (fast)
        ROLL_RATE_DEG_S: 3,        // bank builds up at most this fast when a turn starts (roll-out stays natural)
        JOYSTICK_OVERRIDE: true,
        SYNC_INDICATOR: true,      // ELEV / THR bars: put your stick and throttle on the AP's position before disconnecting
        SYNC_MARGIN: 0.02,         // matched within 2 % of the full range
        SYNC_SCALE: 0.85,          // size of the sync bars
        SYNC_ELEV_UP_IS_PULL: true,// elevator bar: top = pull (nose up)   // AP on: joystick/throttle/pedals cannot fight the autopilot (set false to test without)
        OVERRIDE_THROTTLE: true,
        TICK_MS: 100
    };

    const NM_TO_M = 1852, M_TO_FT = 3.28084;
    const $ = sel => document.querySelector(sel);
    const log = (...a) => console.log('[AP+]', ...a);
    const FIELDS = { speed: 'setSpeed', course: 'setCourse', altitude: 'setAltitude', verticalSpeed: 'setVerticalSpeed' };

    // ------------------------------------------------------------ state
    const S = {
        loc: 'off', gs: 'off',
        gsVs: null,            // smoothed V/S commanded by the glideslope
        locPhase: null,        // null = decide, 'hold' = keep the heading, 'track' = follow the centreline
        locHold: null, locTurnHdg: null, locWatch: null, lastHdgT: null,
        vsCmd: null, lastVsT: 0,
        lnav: false, lnavIdx: 0,
        tgt: { speed: null, course: null, altitude: null, verticalSpeed: null },
        set: {},
        inTurnOn: false,
        apCmd: null, apThrottle: false, apThr: null,
        pg: { active: false, badT: 0, I: 0, out: undefined, lastTh: null, lastT: 0 },
        hooked: false,
        gsKts: null, track: null, crab: 0, lastPos: null,
        lastFrame: 0,
        loggedNavaid: null, lastG: null
    };
    window.GEOFS_APPLUS = S;
    S.version = '1.9.7';
    S.cfg = CFG;   // live tuning from the console: GEOFS_APPLUS.cfg.SENS_ELEV_AIRCRAFT['a380'] = 2 (takes effect next frame)

    // ------------------------------------------------------------ CSS
    const style = document.createElement('style');
    style.id = 'geofs-applus-style';
    style.textContent = `
    .geofs-autopilot-bar .geofs-autopilot-controls { display: block !important; }
    .geofs-autopilot-bar { overflow: visible !important; }
    #geofs-applus-pads { position: absolute; display: flex; gap: 4px; z-index: 5; white-space: nowrap; }
    #geofs-applus-pads .geofs-applus-pad { position: relative !important; margin: 0 !important; float: none !important; cursor: pointer; }
    #geofs-applus-pads .geofs-applus-status {
        position: absolute; left: 0; right: 0; top: 100%; margin-top: 2px; pointer-events: none;
        font: bold 8px/9px Arial, sans-serif; letter-spacing: .6px; text-align: center;
        color: #fff; text-shadow: 0 0 2px #000, 0 0 3px #000; white-space: nowrap; }
    #geofs-applus-pads .geofs-applus-status.armed    { color: #ffb340; }
    #geofs-applus-pads .geofs-applus-status.captured { color: #5dff6a; }
    /* pill shape like the AUTOPILOT pad, for the pad, its shadow and the coloured label */
    #geofs-applus-pads .geofs-applus-pad,
    #geofs-applus-pads .geofs-applus-pad .control-pad-label { border-radius: 999px !important; }
    #geofs-applus-pads .geofs-applus-pad .control-pad-label { overflow: hidden; }
    #geofs-applus-pads .geofs-applus-info {
        display: none; position: absolute; left: 50%; top: calc(100% + 14px); transform: translateX(-50%);
        padding: 4px 8px; border-radius: 6px; background: rgba(20, 24, 28, .88); color: #fff;
        font: 11px/14px Arial, sans-serif; white-space: nowrap; pointer-events: none; z-index: 10; }
    #geofs-applus-pads .geofs-applus-info:empty { display: none !important; }
    #geofs-applus-pads .geofs-applus-pad:hover .geofs-applus-info { display: block; }
    #geofs-applus-pads .geofs-applus-pad .control-pad-label.applus-amber {
        background: rgba(255, 152, 0, .72) !important; color: #fff !important; }
    `;
    document.head.appendChild(style);

    // ------------------------------------------------------------ helpers
    const rad = d => d * Math.PI / 180, deg = r => r * 180 / Math.PI;
    const angDiff = (a, b) => ((a - b + 540) % 360 + 360) % 360 - 180;
    const wrap360 = a => (a % 360 + 360) % 360;
    const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
    function distNm(a, b) {
        const dLat = rad(b.lat - a.lat), dLon = rad(b.lon - a.lon);
        const h = Math.sin(dLat / 2) ** 2 + Math.cos(rad(a.lat)) * Math.cos(rad(b.lat)) * Math.sin(dLon / 2) ** 2;
        return 2 * 3440.065 * Math.asin(Math.min(1, Math.sqrt(h)));
    }
    // point at distance nm on initial bearing brg from p (great circle)
    function destPoint(p, brg, nm) {
        const d = nm / 3440.065, t = rad(brg), la1 = rad(p.lat), lo1 = rad(p.lon);
        const la2 = Math.asin(Math.sin(la1) * Math.cos(d) + Math.cos(la1) * Math.sin(d) * Math.cos(t));
        const lo2 = lo1 + Math.atan2(Math.sin(t) * Math.sin(d) * Math.cos(la1), Math.cos(d) - Math.sin(la1) * Math.sin(la2));
        return { lat: deg(la2), lon: ((deg(lo2) + 540) % 360) - 180 };
    }
    // position relative to the great-circle leg from -> to: cross-track (NM, + = right of the leg),
    // along-track from 'from' (NM), remaining along the leg (NM) and the leg's course at the abeam point
    function legGeometry(from, to, me) {
        const R = 3440.065;
        const d13 = distNm(from, me) / R, t13 = rad(bearingDeg(from, me)), t12 = rad(bearingDeg(from, to));
        const xt = Math.asin(clamp(Math.sin(d13) * Math.sin(t13 - t12), -1, 1));
        let at = Math.acos(clamp(Math.cos(d13) / Math.max(1e-9, Math.cos(xt)), -1, 1));
        if (Math.cos(t13 - t12) < 0) at = -at;                       // behind the start of the leg
        const legLen = distNm(from, to);
        const atNm = at * R, abeam = destPoint(from, deg(t12), atNm);
        const crs = atNm < legLen - 0.05 ? bearingDeg(abeam, to) : bearingDeg(from, to) ;
        return { xtk: xt * R, along: atNm, remain: legLen - atNm, legLen, crs };
    }
    function bearingDeg(a, b) {
        const dLon = rad(b.lon - a.lon);
        const y = Math.sin(dLon) * Math.cos(rad(b.lat));
        const x = Math.cos(rad(a.lat)) * Math.sin(rad(b.lat)) - Math.sin(rad(a.lat)) * Math.cos(rad(b.lat)) * Math.cos(dLon);
        return wrap360(deg(Math.atan2(y, x)));
    }
    const ap = () => (window.geofs && geofs.autopilot) || null;
    const av = () => (window.geofs && geofs.animation && geofs.animation.values) || {};
    function ownPos() {
        try {
            const l = geofs.aircraft.instance.llaLocation;
            if (l && isFinite(l[0]) && isFinite(l[1])) return { lat: l[0], lon: l[1], altM: l[2] };
        } catch (e) {}
        return null;
    }
    function planeHeading() {
        const v = av();
        if (typeof v.heading360 === 'number') return v.heading360;
        if (typeof v.heading === 'number') return wrap360(v.heading);
        try { return wrap360(geofs.aircraft.instance.htg); } catch (e) { return null; }
    }
    function altFt() {
        const v = av();
        if (typeof v.altitude === 'number') return v.altitude;
        const p = ownPos(); return p ? p.altM * M_TO_FT : null;
    }
    function norm(field, v) {
        const n = Number(v);
        if (v === null || v === undefined || v === '' || !isFinite(n)) return null;
        if (field === 'course') return Math.round(wrap360(n) * 10) / 10;
        if (field === 'speed') return n < 5 ? Math.round(n * 100) / 100 : Math.round(n);
        return Math.round(n);
    }
    // ground speed + ground track from our own position (cancels wind and any heading-reference offset)
    function updateTrack(me) {
        const now = performance.now();
        if (!me) return;
        if (S.lastPos) {
            const dtS = (now - S.lastPos.t) / 1000;
            const dNm = distNm(S.lastPos, me);
            if (dtS > 0.05) {
                const inst = dNm / (dtS / 3600);
                if (inst < 1500) S.gsKts = S.gsKts === null ? inst : S.gsKts * 0.85 + inst * 0.15;
                if (dNm * NM_TO_M > 3) {
                    const trk = bearingDeg(S.lastPos, me), hdg = planeHeading();
                    S.track = S.track === null ? trk : wrap360(S.track + angDiff(trk, S.track) * 0.25);
                    const turnRate = (hdg !== null && S.lastHdgT !== null) ? Math.abs(angDiff(hdg, S.lastHdgT)) / dtS : 99;
                    if (hdg !== null && S.gsKts > 40 && turnRate < 1.5) {   // only while flying straight
                        const c = angDiff(hdg, S.track);
                        if (Math.abs(c) < 25) S.crab = S.crab + (c - S.crab) * 0.05;
                    }
                    S.lastHdgT = hdg;
                }
            }
        }
        S.lastPos = { lat: me.lat, lon: me.lon, t: now };
    }
    const groundSpeedKts = () => (S.gsKts !== null && S.gsKts > 1) ? S.gsKts : (Number(av().kias) || 0);

    // ------------------------------------------------------------ navaid (ILS) access
    function nav1() { try { return geofs.nav.units.NAV1; } catch (e) { return null; } }
    function tunedILS() {
        const u = nav1(); if (!u || !u.navaid) return null;
        const n = u.navaid;
        const t = String(n.type || '').toUpperCase();
        const typeDef = geofs.nav.types && geofs.nav.types[t];
        const isILS = t === 'ILS' || (typeDef && typeDef.ILS) || u.VNAVCapable;
        if (!isILS) return null;
        const lat = Number(n.lat !== undefined ? n.lat : n.latitude);
        const lon = Number(n.lon !== undefined ? n.lon : n.longitude);
        if (!isFinite(lat) || !isFinite(lon)) return null;
        let course = n.course !== undefined ? n.course : (n.heading !== undefined ? n.heading : (n.bearing !== undefined ? n.bearing : n.hdg));
        if (!isFinite(Number(course))) course = Number(u.OBS) || 0;
        let slope = Number(n.slope !== undefined ? n.slope : (n.glideslope !== undefined ? n.glideslope : n.glideSlope));
        if (!isFinite(slope) || slope <= 0 || slope > 10) slope = CFG.DEFAULT_SLOPE_DEG;
        let elev = Number(n.elevation !== undefined ? n.elevation : (n.elev !== undefined ? n.elev : n.alt));
        if (!isFinite(elev)) elev = 0;
        const elevFt = CFG.NAVAID_ELEV_IS_METERS ? elev * M_TO_FT : elev;
        const nKey = (n.id || n.name || '') + '|' + lat.toFixed(5) + '|' + lon.toFixed(5);
        if (S.loggedNavaid !== nKey) {
            S.loggedNavaid = nKey; S.locPhase = null; S.crab = 0;
            log('ILS tuned:', n.id || n.name || n.frequency, { lat, lon, course: Number(course), slope, elevRaw: elev, elevFt: Math.round(elevFt), keys: Object.keys(n) });
        }
        return { nav: n, lat, lon, course: wrap360(Number(course)), slope, elevFt };
    }
    function extendILSRange() {
        try {
            const m = CFG.LOC_RANGE_NM * NM_TO_M;
            if (geofs.nav.types && geofs.nav.types.ILS && geofs.nav.types.ILS.range < m) geofs.nav.types.ILS.range = m;
            const u = nav1();
            if (u && u.navaid && typeof u.navaid.range === 'number' && u.navaid.range < m &&
                String(u.navaid.type).toUpperCase() === 'ILS') u.navaid.range = m;
        } catch (e) {}
    }

    // ------------------------------------------------------------ flight plan (NAV button)
    function fpWaypoints() {
        try {
            const fp = geofs.flightPlan;
            let a = fp && (fp.waypointArray || fp.waypoints);
            if (!a && fp && typeof fp.getWaypointArray === 'function') a = fp.getWaypointArray();
            return Array.isArray(a) ? a.filter(w => w && isFinite(w.lat) && isFinite(w.lon)) : [];
        } catch (e) { return []; }
    }

    // ------------------------------------------------------------ UI: LOC / GS pads next to the panel
    // LOC / GS are clones of the native AUTOPILOT pad, so they get exactly the same pill shape and colours
    const WANT = { loc: 'transp-pad', gs: 'transp-pad', step: 'transp-pad', bank: 'transp-pad' };
        function makePad(native, key, text) {
        const p = native.cloneNode(true);             // markup + classes only, no GeoFS event handlers
        const cs = getComputedStyle(native);
        ['id', 'for', 'title', 'data-tooltip-classname', 'data-upgraded', 'tabindex'].forEach(a => p.removeAttribute(a));
        p.querySelectorAll('[title]').forEach(e => e.removeAttribute('title'));
        p.classList.remove('geofs-autopilot-pad', 'green-pad');   // no GeoFS hover/tooltip/click hooks on our pads
        p.style.width = cs.width; p.style.height = cs.height;
        p.classList.add('geofs-applus-pad');
        p.dataset.applus = key;
        const l = p.querySelector('.control-pad-label');
        l.textContent = text;
        l.classList.remove('green-pad', 'orange-pad', 'red-pad', 'applus-amber');
        l.classList.add('transp-pad');
        const st = document.createElement('span');
        st.className = 'geofs-applus-status';
        p.appendChild(st);
        const info = document.createElement('span');
        info.className = 'geofs-applus-info';
        p.appendChild(info);
        // if GeoFS ever recolours every autopilot pad, put our own colour straight back
        new MutationObserver(() => {
            const w = WANT[key];
            if (!l.classList.contains(w) || ['green-pad', 'orange-pad', 'applus-amber', 'transp-pad'].some(c => c !== w && l.classList.contains(c))) {
                l.classList.remove('green-pad', 'orange-pad', 'applus-amber', 'transp-pad');
                l.classList.add(w);
            }
        }).observe(l, { attributes: true, attributeFilter: ['class'] });
        return p;
    }
    function buildButtons() {
        const bar = $('.geofs-autopilot-bar');
        if (!bar || $('#geofs-applus-pads')) return;
        const native = bar.querySelector('.geofs-autopilot-pad');
        if (!native || !native.querySelector('.control-pad-label')) return;
        if (getComputedStyle(bar).position === 'static') bar.style.position = 'relative';
        const wrap = document.createElement('div');
        wrap.id = 'geofs-applus-pads';
        wrap.appendChild(makePad(native, 'loc', 'LOC'));
        wrap.appendChild(makePad(native, 'gs', 'GS'));
        wrap.appendChild(makePad(native, 'step', 'STEP'));
        wrap.appendChild(makePad(native, 'bank', 'BANK'));
        bar.appendChild(wrap);
        wrap.querySelector('[data-applus="loc"]').addEventListener('click', e => { e.stopPropagation(); toggleLOC(); });
        wrap.querySelector('[data-applus="gs"]').addEventListener('click', e => { e.stopPropagation(); toggleGS(); });
        wrap.querySelector('[data-applus="step"]').addEventListener('click', e => { e.stopPropagation(); setStep(!S.step); });
        // BANK: click = next setting (AUTO > 10 > 15 > 20 > 25 > 30 > AUTO), right-click = previous
        const bankPad = wrap.querySelector('[data-applus="bank"]');
        bankPad.addEventListener('click', e => { e.stopPropagation(); cycleBank(1); });
        bankPad.addEventListener('contextmenu', e => { e.preventDefault(); e.stopPropagation(); cycleBank(-1); });
        ['mousedown', 'mouseup', 'pointerdown', 'pointerup', 'touchstart', 'touchend', 'dblclick', 'mouseover', 'mouseout', 'pointerover', 'pointerout'].forEach(ev => wrap.addEventListener(ev, e => e.stopPropagation()));
        log('LOC / GS pads added');
    }
    // same height / shape as the AUTOPILOT pad, directly right of the value row
    let lastLayout = '';
    function layoutButtons() {
        const bar = $('.geofs-autopilot-bar'), wrap = $('#geofs-applus-pads');
        if (!bar || !wrap) return;
        const pad = bar.querySelector('.geofs-autopilot-pad');
        const ctl = bar.querySelector('.geofs-autopilot-controls');
        if (!pad) return;
        const br = bar.getBoundingClientRect(), pr = pad.getBoundingClientRect();
        let right = pr.right;
        if (ctl) ctl.querySelectorAll('.geofs-autopilot-control').forEach(c => {
            const r = c.getBoundingClientRect();
            if (r.width && r.right > right) right = r.right;
        });
        const left = Math.round(right - br.left + 6), top = Math.round(pr.top - br.top), h = Math.round(pr.height);
        const key = left + '|' + top + '|' + h;
        if (key === lastLayout || !h) return;
        lastLayout = key;
        wrap.style.left = left + 'px';
        wrap.style.top = top + 'px';
    }
    const TIPS = { loc: '', gs: '', step: '', bank: '' };
    function setBtn(which, state, text, tip) {
        const b = document.querySelector(`.geofs-applus-pad[data-applus="${which}"]`);
        if (!b) return;
        const lab = b.querySelector('.control-pad-label'), st = b.querySelector('.geofs-applus-status');
        const want = state === 'captured' ? 'green-pad' : state === 'armed' ? 'applus-amber' : 'transp-pad';
        WANT[which] = want;
        if (!lab.classList.contains(want)) {
            lab.classList.remove('green-pad', 'transp-pad', 'orange-pad', 'applus-amber');
            lab.classList.add(want);
        }
        const cls = 'geofs-applus-status ' + state;
        if (st.className !== cls) st.className = cls;
        if (st.textContent !== text) st.textContent = text;
        if (tip !== undefined && TIPS[which] !== tip) {
            TIPS[which] = tip;
            const info = b.querySelector('.geofs-applus-info');
            if (info) info.textContent = tip;
        }
        if (b.hasAttribute('title')) b.removeAttribute('title');
    }
    function flash(which) {
        const b = document.querySelector(`.geofs-applus-pad[data-applus="${which}"] .control-pad-label`);
        if (!b) return;
        b.style.outline = '2px solid #ff4a3d';
        setTimeout(() => { b.style.outline = ''; }, 500);
    }

    // ------------------------------------------------------------ LOC / GS logic
    function ilsGeometry() {
        const ils = tunedILS(), me = ownPos();
        if (!ils || !me) return null;
        const d = distNm(me, ils);
        const brg = bearingDeg(me, ils);
        const dev = angDiff(brg, ils.course);                 // + = left of the centreline -> turn right
        const xtk = d * Math.sin(rad(dev));                    // cross-track NM, + = left
        const gpAlt = ils.elevFt + Math.tan(rad(ils.slope)) * d * NM_TO_M * M_TO_FT;
        const alt = altFt();
        return { ils, d, brg, dev, xtk, gpAlt, alt, err: alt === null ? null : gpAlt - alt };
    }
    const locInRange = g => !!g && g.d <= CFG.LOC_RANGE_NM;
    const gsInCone = g => !!g && g.d <= CFG.GS_RANGE_NM && Math.abs(g.dev) <= CFG.GS_MAX_ANGLE;

    function locCanCapture(g) {
        if (!locInRange(g) || Math.abs(g.dev) > CFG.LOC_CAPTURE_MAX_DEV) return false;
        const hdg = planeHeading();
        return hdg === null || Math.abs(angDiff(hdg, g.ils.course)) <= CFG.LOC_CAPTURE_MAX_HDG;
    }
    const gsCanCapture = g => gsInCone(g) && g.err !== null &&
        g.err <= CFG.GS_CAPTURE_BELOW_FT && g.err >= -CFG.GS_CAPTURE_ABOVE_FT;

    function captureLOC(g) {
        // the heading you had selected (HDG bug / NAV course) when LOC captured: it keeps turning to that one first
        S.locSelHdg = S.tgt.course !== null && isFinite(S.tgt.course) ? Number(S.tgt.course) : null;
        S.loc = 'captured'; S.lnav = false; S.locPhase = null; S.locWatch = null; S.xtkPrev = null; S.xtkRate = null;
        log('LOC captured at', g.d.toFixed(1), 'NM, xtk', Math.round(g.xtk * NM_TO_M), 'm');
    }
    function captureGS(g) {
        S.gs = 'captured';
        S.gsVs = Math.min(0, Number(av().verticalSpeed) || 0);
        S.gsCapT = performance.now(); S.gsEst = false;
        log('GS captured at', g.d.toFixed(1), 'NM,', Math.round(-g.err), 'ft from the path');
    }
    // armed -> captured as soon as possible; captured -> armed when you leave the usable area
    function checkCaptures(g) {
        if (!g) return;
        if (S.loc === 'armed' && locCanCapture(g)) captureLOC(g);
        else if (S.loc === 'captured' && !locInRange(g)) { S.loc = 'armed'; S.locPhase = null; }
        if (S.gs === 'armed' && gsCanCapture(g)) captureGS(g);
        else if (S.gs === 'captured' && g.d > CFG.GS_RANGE_NM + 1) { S.gs = 'armed'; S.gsVs = null; }
    }

    // button: off -> captured (when AVAIL) or armed;  armed/captured -> off
    function toggleLOC() {
        if (S.loc !== 'off') { S.loc = 'off'; S.locPhase = null; log('LOC off'); return; }
        const g = ilsGeometry();
        if (!g) { flash('loc'); return; }
        S.lnav = false;
        if (locCanCapture(g)) captureLOC(g);
        else { S.loc = 'armed'; log('LOC armed'); }
    }
    function toggleGS() {
        if (S.gs !== 'off') { S.gs = 'off'; S.gsVs = null; log('GS off'); return; }
        const g = ilsGeometry();
        if (!g) { flash('gs'); return; }
        if (gsCanCapture(g)) captureGS(g);
        else { S.gs = 'armed'; log('GS armed'); }
    }

    // planned turn-in: bank, radius and turn rate follow from the ground speed (faster = wider, earlier)
    function turnPlan(bankOverride) {
        const v = Math.max(60, groundSpeedKts()) * 0.514444;          // m/s
        let maxBank = 25, ratio = 1;
        try {
            const d = geofs.autopilot.definition;
            if (Number(d.maxBankAngle) > 0) maxBank = Number(d.maxBankAngle);
            if (Number(d.targetBankAngleRatio) > 0) ratio = Number(d.targetBankAngleRatio);
        } catch (e) {}
        const bank = bankOverride ? clamp(bankOverride, 5, maxBank) : Math.max(8, maxBank * CFG.LOC_TURN_BANK_FRAC);
        const R = v * v / (9.81 * Math.tan(rad(bank)) * turnK());     // turn radius (m), with GeoFS's real turn rate
        return { v, bank, R, maxBank, rate: deg(v / R), lead: bank / (ratio * hdgLoopGain()) };  // rate in deg/s, lead = heading offset that gives `bank`
    }
    // cross-track distance (m) at which a turn of `interceptDeg` must start to roll out on the centreline
    function turnLeadM(interceptDeg) {
        const P = turnPlan();
        const th = rad(Math.min(90, Math.abs(interceptDeg)));
        return P.R * (1 - Math.cos(th)) + P.v * CFG.LOC_LEAD_LAG_S * Math.sin(th);
    }

    // runs every simulation frame, inside geofs.autopilot.update -> smooth like the vanilla ILS
    function navFrame(A) {
        const now = performance.now();
        const dt = S.lastFrame ? clamp((now - S.lastFrame) / 1000, 0, 0.25) : 0;
        S.lastFrame = now;
        if ((S.loc === 'off' && S.gs === 'off') || dt === 0) return;
        const g = ilsGeometry();
        if (!g) return;
        checkCaptures(g);

        // ---- LOC
        if (S.loc === 'captured') {
            const xtkM = g.xtk * NM_TO_M;
            const ph = planeHeading();
            const trk = S.track !== null ? S.track : ph;
            const ia = trk === null ? 0 : angDiff(trk, g.ils.course);           // + = track right of the course
            const converging = Math.sign(ia) === Math.sign(g.xtk) && Math.abs(ia) >= CFG.LOC_MIN_INTERCEPT && Math.abs(ia) <= 100;

            // where would the current track meet the centreline (NM before the ILS antenna)?
            const tanIa = Math.tan(rad(Math.min(89, Math.abs(ia))));
            const joinNm = tanIa > 1e-3 ? g.d * Math.cos(rad(g.dev)) - Math.abs(g.xtk) / tanIa : -Infinity;
            const joinsEarly = joinNm >= CFG.LOC_MIN_JOIN_NM;
            // captured while banking: roll out on the present heading first, then decide (unless already turning the right way, late)
            const roll = Number(av().aroll) || 0;                             // aroll < 0 = turning right
            const turningDir = Math.abs(roll) > 5 ? (roll < 0 ? 1 : -1) : 0;
            const needDir = Math.sign(angDiff(g.ils.course, trk === null ? 0 : trk));
            const lateTurn = converging && Math.abs(ia) > 20 && !(joinsEarly && Math.abs(xtkM) > turnLeadM(ia));
            let rollOut = false;
            let sel = CFG.LOC_KEEP_SELECTED_HDG && S.locPhase === null ? S.locSelHdg : null;
            if (sel !== null) {
                const iaSel = angDiff(sel, g.ils.course);                    // the selected heading must bring you to the centreline
                const conv = Math.sign(iaSel) === Math.sign(g.xtk) && Math.abs(iaSel) >= CFG.LOC_MIN_INTERCEPT && Math.abs(iaSel) <= 100;
                if (!conv || Math.abs(xtkM) <= turnLeadM(iaSel)) { sel = null; S.locSelHdg = null; }   // not useful / turn-in point reached
            }
            const toSel = sel !== null && ph !== null && Math.abs(angDiff(sel, ph)) > 3;
            if (S.locPhase === null && ph !== null && (turningDir !== 0 || toSel) && !(lateTurn && turningDir === needDir)) {
                if (!S.locRollOut) {
                    S.locRollOut = true;
                    log(sel !== null ? 'LOC: flying the selected heading ' + Math.round(sel) + ' first, holding it until the turn-in point'
                                     : 'LOC: rolling out on the present heading first');
                }
                rollOut = true;
            } else S.locRollOut = false;
            const closing = Math.sign(ia) === Math.sign(g.xtk) && Math.abs(ia) >= CFG.LOC_MIN_INTERCEPT;
            if (S.locPhase === null && !rollOut && closing && Math.abs(ia) > 100 && Math.abs(xtkM) > turnLeadM(90) && ph !== null) {
                // pointing more than 100° away from the runway course (e.g. still on the base turn): turn to a 90° intercept, then hold
                S.locPhase = 'hold'; S.locHold = Math.round(wrap360(g.ils.course + Math.sign(ia) * 90)) % 360;
                log('LOC: turning to a 90° intercept heading', S.locHold + ', holding it until the turn-in point');
            }
            if (S.locPhase === null && !rollOut) {
                S.locSelHdg = null;                                              // used for the first decision only (not after a re-align)
                if (converging && joinsEarly && Math.abs(xtkM) > turnLeadM(ia) && ph !== null) {
                    S.locPhase = 'hold'; S.locHold = Math.round(sel !== null && Math.abs(angDiff(sel, ph)) <= 5 ? wrap360(sel) : ph) % 360;
                    log('LOC: holding heading', S.locHold, 'until the turn-in point');
                } else if (converging && Math.abs(ia) > 20 && ph !== null) {
                    S.locPhase = 'turn'; S.locBank = null; S.locTurnHdg = ph;
                    log('LOC: captured late, turning onto the course now');
                } else S.locPhase = 'track';
            }
            if (S.locPhase === 'hold' && !joinsEarly && Math.abs(xtkM) > turnLeadM(ia)) {
                S.locPhase = 'track';
                log('LOC: heading would join too close to the runway, intercepting the centreline instead');
            }
            if (S.locPhase === 'hold' && (!closing || Math.abs(xtkM) <= turnLeadM(ia))) {
                S.locPhase = 'turn'; S.locBank = null; S.locTurnHdg = ph !== null ? ph : S.locHold;
                const P = turnPlan();
                log('LOC: turning in,', Math.round(xtkM), 'm from the centreline, bank', Math.round(P.bank) + '°, radius', Math.round(P.R), 'm');
            }

            // cross-track rate (NM/s, filtered) -> aim at where the error will be in LOC_TD s: damps the final join
            // rate measured over >= 0.5 s (single frames are noisy), limited to what the aircraft can physically do
            if (!S.xtkPrev || typeof S.xtkPrev !== 'object') S.xtkPrev = { x: g.xtk, t: now };
            else if (now - S.xtkPrev.t >= 500) {
                const maxR = Math.max(60, groundSpeedKts()) / 3600;                 // NM/s
                const rate = clamp((g.xtk - S.xtkPrev.x) / ((now - S.xtkPrev.t) / 1000), -maxR, maxR);
                S.xtkRate = S.xtkRate === undefined || S.xtkRate === null ? rate : S.xtkRate + (rate - S.xtkRate) * 0.35;
                S.xtkPrev = { x: g.xtk, t: now };
            }
            const xtkPred = g.xtk + (S.xtkRate || 0) * CFG.LOC_TD;
            // damping: aim at the predicted error when it is smaller; if it would cross the centreline, just fly the
            // course (never steer the other way before crossing - that made it weave)
            const xtkUse = Math.sign(xtkPred) !== Math.sign(g.xtk) ? 0 : (Math.abs(xtkPred) < Math.abs(g.xtk) ? xtkPred : g.xtk);
            const corr = clamp(xtkUse * CFG.LOC_K, -CFG.LOC_MAX_INTERCEPT, CFG.LOC_MAX_INTERCEPT);
            const trackHdg = wrap360(g.ils.course + corr + S.crab);     // fly the track, not the heading (wind)
            let hdg;
            if (rollOut) hdg = wrap360(sel !== null ? sel : ph);
            else if (S.locPhase === 'hold') hdg = S.locHold;
            else if (S.locPhase === 'turn') {
                // a steady, constant-bank turn: the commanded heading walks towards the centreline at the planned rate
                // bank adapts: gentle when there is room, steeper (up to the aircraft's max) when the centreline is close
                let P = turnPlan();
                const th = Math.abs(angDiff(g.ils.course, trk === null ? S.locTurnHdg : trk));
                if (th > 2) {
                    const rReq = Math.abs(xtkM) / (1 - Math.cos(rad(Math.min(th, 180)))) - P.v * 2;
                    const bankReq = deg(Math.atan(P.v * P.v / (9.81 * Math.max(rReq, 200))));
                    if (th > 15) P = turnPlan(Math.max(CFG.LOC_MIN_BANK, bankReq));   // wind / early start -> looser, late -> tighter
                    else if (bankReq > P.bank) P = turnPlan(bankReq);
                    S.locBank = P.bank;
                } else if (S.locBank) P = turnPlan(S.locBank);
                const finalHdg = wrap360(g.ils.course + S.crab + clamp(xtkUse * CFG.LOC_K, -5, 5));
                const rem = angDiff(finalHdg, S.locTurnHdg);
                if (Math.abs(rem) < 3) { S.locPhase = 'track'; hdg = trackHdg; log('LOC: on course,', Math.round(xtkM), 'm from the centreline'); }
                else {
                    S.locTurnHdg = wrap360(S.locTurnHdg + Math.sign(rem) * Math.min(Math.abs(rem), P.rate * dt));
                    const left = angDiff(finalHdg, S.locTurnHdg);
                    hdg = wrap360(S.locTurnHdg + Math.sign(left) * Math.min(Math.abs(left), P.lead));
                }
            } else {
                hdg = trackHdg;

                // silent re-alignment in the last part: not getting closer for 8 s -> start over internally
                if (g.d <= CFG.LOC_RESYNC_NM && Math.abs(xtkM) > 40) {
                    if (!S.locWatch) S.locWatch = { t: now, x: Math.abs(xtkM) };
                    else if (now - S.locWatch.t > 8000) {
                        if (Math.abs(xtkM) >= S.locWatch.x - 10) {
                            if (now - (S.locRealignT || -1e9) > 60000) {   // at most once a minute
                                S.locRealignT = now; S.crab = 0; S.locPhase = null;
                                log('LOC: silent re-align,', Math.round(xtkM), 'm off');
                            }
                        }
                        S.locWatch = null;
                    }
                } else S.locWatch = null;
            }
            if (A.mode !== 'HDG' && origSetMode) origSetMode.call(A, 'HDG');
            A.values.course = hdg;
            S.tgt.course = norm('course', hdg);
        }

        // ---- GS
        if (S.gs === 'captured' && g.err !== null) {
            const pathVs = -groundSpeedKts() * 101.2686 * Math.tan(rad(g.ils.slope));
            const gain = g.err > 0 ? CFG.GS_GAIN_BELOW : CFG.GS_GAIN;
            if (Math.abs(g.err) < 40) S.gsEst = true;                  // on the path once: from now on no diving
            const vsMin = S.gsEst ? pathVs - CFG.GS_MAX_STEEPER_FPM : CFG.GS_VS_MIN;
            const raw = clamp(pathVs + g.err * gain, vsMin, CFG.GS_VS_MAX);
            if (S.gsVs === null) S.gsVs = raw;
            // gentle push-over right after capture, then the normal (quicker) tracking
            const sinceCap = S.gsCapT ? (performance.now() - S.gsCapT) / 1000 : 99;
            const capF = clamp(sinceCap / CFG.GS_CAPTURE_S, 0, 1);
            const lp = S.gsVs + (raw - S.gsVs) * Math.min(1, dt / (CFG.GS_SMOOTH_S + 2 * (1 - capF)));
            let slew = CFG.GS_CAPTURE_SLEW_FPM_S + (CFG.GS_SLEW_FPM_S - CFG.GS_CAPTURE_SLEW_FPM_S) * capF;
            // below the path: change at least fast enough to blend onto it without passing above it
            // (needed rate = dV^2 / (2 * remaining height), V/S in fpm, height in ft -> fpm/s)
            if (g.err > 0) slew = Math.max(slew, Math.min(CFG.GS_SLEW_FPM_S, Math.pow(Math.max(0, S.gsVs - pathVs), 2) / (120 * Math.max(5, g.err))));
            const maxStep = slew * dt;
            S.gsVs = Math.min(0, S.gsVs + clamp(lp - S.gsVs, -maxStep, maxStep));
            A.values.verticalSpeed = S.gsVs;
            S.tgt.verticalSpeed = Math.round(S.gsVs);
        }
    }

    // the waypoint the user selected in the GeoFS flight plan (if GeoFS exposes it)
    function fpSelectedIndex(wps) {
        try {
            const fp = geofs.flightPlan || {};
            const sel = fp.trackedWaypoint || fp.activeWaypoint || fp.selectedWaypoint || fp.currentWaypoint;
            if (sel) {
                let i = wps.indexOf(sel);
                if (i < 0 && sel.id !== undefined) i = wps.findIndex(w => w.id === sel.id);
                if (i < 0 && isFinite(sel.lat)) i = wps.findIndex(w => Math.abs(w.lat - sel.lat) < 1e-6 && Math.abs(w.lon - sel.lon) < 1e-6);
                if (i >= 0) return { i, ref: sel };
            }
            const si = wps.findIndex(w => w && w.selected === true);
            if (si >= 0) return { i: si, ref: 'sel:' + si + ':' + wps[si].lat + ':' + wps[si].lon };
            for (const k of ['trackedWaypointIndex', 'activeWaypointIndex', 'currentWaypointIndex']) {
                if (Number.isInteger(fp[k]) && fp[k] >= 0 && fp[k] < wps.length) return { i: fp[k], ref: k + ':' + fp[k] };
            }
        } catch (e) {}
        return null;
    }
    function lnavTurnRadiusNm() {
        let maxBank = 25;
        try { const d = geofs.autopilot.definition; if (Number(d.maxBankAngle) > 0) maxBank = Number(d.maxBankAngle); } catch (e) {}
        if (CFG.BANK_LIMIT) maxBank = Math.min(maxBank, navBankDeg());
        const v = Math.max(60, groundSpeedKts()) * 0.514444;
        // turn radius + the distance flown while the bank builds up (roll-in)
        const rollIn = CFG.BANK_LIMIT ? v * (maxBank / Math.max(0.5, CFG.NAV_ROLL_RATE_DEG_S)) / 2 : 0;
        // with the bank limit the turn is flown at exactly that bank; without it GeoFS may bank a bit less (margin)
        const planBank = CFG.BANK_LIMIT ? maxBank * 0.95 : maxBank * CFG.LNAV_BANK_FRAC;
        return (v * v / (9.81 * Math.tan(rad(planBank)) * turnK()) + rollIn) / NM_TO_M;
    }
    function lnavStep() {
        const A = ap(); const wps = fpWaypoints(), me = ownPos();
        if (!A || !me || !wps.length) { S.lnav = false; log('NAV off: no flight plan'); return; }
        // the user picked another waypoint in the flight plan -> fly to that one
        const sel = fpSelectedIndex(wps);
        if (sel && sel.ref !== S.lnavSelRef) {
            S.lnavSelRef = sel.ref;
            if (sel.i !== S.lnavIdx) { S.lnavIdx = sel.i; S.lnavFrom = { lat: me.lat, lon: me.lon }; S.lnavFromIdx = sel.i; S.lnavDirect = true; S.lnavXtkPrev = null; log('NAV: direct to selected waypoint #' + (sel.i + 1) + ' (leg from the present position)'); }
        }
        if (S.lnavIdx >= wps.length) { S.lnav = false; log('NAV: end of flight plan'); return; }
        const wp = wps[S.lnavIdx], d = distNm(me, wp), brg = bearingDeg(me, wp);
        stepClimbFor(wp, S.lnavIdx);
        // the leg: from the previous waypoint, or from where you were when you went direct to this waypoint
        if (!S.lnavFrom || S.lnavFromIdx !== S.lnavIdx) {
            const fromPrev = S.lnavIdx > 0 && S.lnavFromIdx === S.lnavIdx - 1;
            S.lnavFrom = fromPrev ? wps[S.lnavIdx - 1] : { lat: me.lat, lon: me.lon };
            S.lnavDirect = !fromPrev; S.lnavXtkPrev = null;
            S.lnavFromIdx = S.lnavIdx;
        }
        // DIRECT TO: while the aircraft is still turning towards the waypoint, the leg keeps starting at the present
        // position (pure direct-to). Once the track points at the waypoint (within 5°) the leg is frozen and followed.
        if (S.lnavDirect) {
            const t0 = S.track !== null ? S.track : planeHeading();
            if (t0 === null || Math.abs(angDiff(brg, t0)) > 5) S.lnavFrom = { lat: me.lat, lon: me.lon };
            else { S.lnavDirect = false; log('NAV: established direct to #' + (S.lnavIdx + 1)); }
        }
        const leg = distNm(S.lnavFrom, wp) > 0.3 ? legGeometry(S.lnavFrom, wp, me) : null;
        // lead-turn: switch to the next waypoint once within the distance flown in LNAV_LEAD_S at the present ground speed
        const gsRaw = Number(av().groundSpeedKnt);
        const gs = isFinite(gsRaw) && gsRaw > 0 ? gsRaw : groundSpeedKts();      // fallback: own ground speed from the position
        let lead = Math.max(CFG.LNAV_LEAD_MIN_NM, gs * CFG.LNAV_LEAD_S / 3600);
        const isLast = S.lnavIdx >= wps.length - 1;
        let turn = 0;
        if (CFG.LNAV_TURN_ANTICIPATION && !isLast) {
            // the turn still to make: from where the aircraft is actually heading (on a very short leg, e.g. two
            // waypoints close together, it never lines up with that leg, so the leg's course would understate the turn)
            const trk = S.track !== null ? S.track : planeHeading();
            // (while still in the previous turn the leg's course is used: that turn will end on it)
            const nxt = wps[S.lnavIdx + 1], inCrs = trk !== null && !S.lnavTurning ? trk : (leg ? bearingDeg(S.lnavFrom, wp) : brg);
            turn = Math.abs(angDiff(bearingDeg(wp, nxt), inCrs));
            // fly-by turn like an FMS: start exactly R*tan(turn/2) before the waypoint, so short legs keep a straight
            // part between two turns (the fixed time lead is only used for small turns)
            if (turn >= 8) lead = Math.max(0.2, lnavTurnRadiusNm() * Math.tan(rad(Math.min(turn, 120) / 2)));
            // two waypoints close together: if the turn at the NEXT waypoint has to start before this one is reached,
            // move on to the next one already (otherwise that turn starts late and swings wide)
            if (S.lnavIdx + 2 < wps.length) {
                const nxt2 = wps[S.lnavIdx + 2], legN = distNm(wp, nxt);
                const turn2 = Math.abs(angDiff(bearingDeg(nxt, nxt2), turn >= 8 ? bearingDeg(wp, nxt) : inCrs));
                if (turn2 >= 8) lead = Math.max(lead, lnavTurnRadiusNm() * Math.tan(rad(Math.min(turn2, 120) / 2)) - legN);
            }
        }
        // distance still to go ALONG the leg (so a waypoint passed abeam counts as passed, wherever you are sideways)
        const toGo = leg ? leg.remain : d;
        const inLead = toGo < lead;
        const behind = CFG.LNAV_BEHIND_SAFETY && !!leg && leg.remain < 0;
        if (!isLast && (inLead || behind)) {                                       // only forwards; the last one keeps being flown to
            S.lnavIdx++;
            S.lnavFromIdx = S.lnavIdx - 1;                                         // next leg starts at the waypoint just reached
            S.lnavFrom = null; S.lnavXtkPrev = null; S.lnavSeqT = performance.now(); S.lnavTurning = turn >= 8;
            log('NAV: waypoint #' + S.lnavIdx + (behind && !inLead ? ' passed abeam' : ' reached (lead ' + lead.toFixed(2) + ' NM)') + ', next #' + (S.lnavIdx + 1));
            return;
        }
        // steering: follow the leg, rejoining it at an angle that shrinks as you get closer to it; wind via the crab angle
        let track = brg;
        // in the fly-by turn: turn straight to the new leg's course (the turn itself brings you onto the leg),
        // cross-track tracking takes over once the turn is nearly done
        if (S.lnavTurning && leg) {
            const t0 = S.track !== null ? S.track : planeHeading();
            if (t0 === null || Math.abs(angDiff(leg.crs, t0)) < 12 || performance.now() - (S.lnavSeqT || 0) > 90000) S.lnavTurning = false;
        }
        if (S.lnavTurning && leg) track = leg.crs;
        else if (CFG.LNAV_LEG_TRACKING && leg && !(isLast && toGo < lead)) {
            const look = Math.max(CFG.LNAV_LOOKAHEAD_MIN_NM, gs * CFG.LNAV_LOOKAHEAD_S / 3600);
            // damping like LOC: use where the cross-track error will be in LOC_TD s when that is closer (no S-curves)
            const now = performance.now();
            if (S.lnavXtkPrev && now > S.lnavXtkPrev.t) {
                const r = (leg.xtk - S.lnavXtkPrev.x) / ((now - S.lnavXtkPrev.t) / 1000);
                S.lnavXtkRate = S.lnavXtkRate == null ? r : S.lnavXtkRate + (r - S.lnavXtkRate) * Math.min(1, (now - S.lnavXtkPrev.t) / 1000 / 2);
            } else S.lnavXtkRate = 0;
            S.lnavXtkPrev = { x: leg.xtk, t: now };
            const pred = leg.xtk + (S.lnavXtkRate || 0) * CFG.LOC_TD;
            const xUse = Math.sign(pred) !== Math.sign(leg.xtk) ? pred * 0.5 : (Math.abs(pred) < Math.abs(leg.xtk) ? pred : leg.xtk);
            track = leg.crs + clamp(-deg(Math.atan2(xUse, look)), -CFG.LNAV_MAX_INTERCEPT, CFG.LNAV_MAX_INTERCEPT);
        }
        const brgCmd = wrap360(track + (CFG.LNAV_LEG_TRACKING ? S.crab : 0));
        // write the course directly (setCourse would switch GeoFS to HDG mode and end NAV)
        const hdg = Math.round(brgCmd * 10) / 10 % 360;
        if (A.mode !== 'HDG' && origSetMode) origSetMode.call(A, 'HDG');
        A.values.course = hdg;
        S.tgt.course = norm('course', hdg);
    }
    function startLNAV() {
        const wps = fpWaypoints(), me = ownPos();
        if (!wps.length || !me) return false;
        let sel = fpSelectedIndex(wps);
        S.lnavSelRef = sel ? sel.ref : null;
        if (sel) {   // a selection made long ago that is now behind you is ignored (e.g. the departure point)
            const trk = S.track !== null ? S.track : planeHeading();
            const behind = trk !== null && Math.abs(angDiff(bearingDeg(me, wps[sel.i]), trk)) > 100;
            const recent = performance.now() - (S.fpSelT || 0) < 120000;
            if (behind && !recent) sel = null;
        }
        if (sel) S.lnavIdx = sel.i;                       // the waypoint you selected in the flight plan
        else {
            let best = 0, bd = Infinity;
            wps.forEach((w, i) => { const d = distNm(me, w); if (d < bd) { bd = d; best = i; } });
            S.lnavIdx = bd < 1.5 ? Math.min(best + 1, wps.length - 1) : best;
        }
        // leg start: on the route already (close to the leg from the previous waypoint) -> rejoin that leg,
        // otherwise (or after selecting a waypoint) fly a direct leg from the present position
        S.lnavFrom = { lat: me.lat, lon: me.lon }; S.lnavFromIdx = S.lnavIdx; S.lnavDirect = true; S.lnavXtkPrev = null;
        let how = 'direct from the present position';
        if (!sel && S.lnavIdx > 0) {
            const g = legGeometry(wps[S.lnavIdx - 1], wps[S.lnavIdx], me);
            if (Math.abs(g.xtk) < 3 && g.along > -1 && g.remain > 0) { S.lnavFrom = wps[S.lnavIdx - 1]; S.lnavDirect = false; how = 'on the leg from #' + S.lnavIdx; }
        }
        S.lnav = true; S.loc = 'off';
        log('LNAV on, waypoint #' + (S.lnavIdx + 1) + '/' + wps.length + ', ' + how);
        return true;
    }

    // ------------------------------------------------------------ panel values: only you (or LOC/GS) change them
    function record(field, v) {
        const n = norm(field, v);
        if (n === null) return;
        S.tgt[field] = n;
        S.set[field] = true;
    }
    // speed of sound (kts) at an altitude (ISA), and the present ratio TAS/IAS
    function soundKts(altFtV) { const T = Math.max(216.65, 288.15 - 0.0019812 * (altFtV || 0)); return 661.47 * Math.sqrt(T / 288.15); }
    function convertSpeed(v, toMach) {
        const a = av(), alt = altFt() || 0;
        const kias = Number(a.kias), ktas = Number(a.ktas);
        const ratio = kias > 50 && ktas > 50 ? ktas / kias : 1 + alt / 1000 * 0.02;   // TAS per IAS right now
        return toMach ? Math.round(v * ratio / soundKts(alt) * 100) / 100 : Math.round(v * soundKts(alt) / ratio);
    }
    function checkSpeedMode(A) {
        const m = A.speedMode || 'knots';
        if (S.speedMode === undefined) { S.speedMode = m; return; }
        if (m === S.speedMode) return;
        const toMach = m === 'mach', had = S.tgt.speed;
        S.speedMode = m;
        if (had === null) return;
        const gv = Number(A.values.speed);
        // GeoFS converted the value itself? keep that, otherwise convert ours (0.85 kts / mach 280 never happen)
        const plausible = isFinite(gv) && (toMach ? gv > 0.05 && gv < 5 : gv >= 30);
        const v = plausible && gv !== had ? gv : convertSpeed(had, toMach);
        S.tgt.speed = norm('speed', v);
        A.values.speed = S.tgt.speed;
        if (typeof A.values.IAS === 'number' && !toMach) A.values.IAS = S.tgt.speed;
        log('speed mode ' + (toMach ? 'mach' : 'knots') + ':', had, '->', S.tgt.speed);
        writeDisplays();
    }
    function restoreValues() {
        const A = ap(); if (!A || !A.values) return;
        checkSpeedMode(A);
        if (S.step && S.tgt.verticalSpeed !== CFG.STEP_CLIMB_VS) S.tgt.verticalSpeed = CFG.STEP_CLIMB_VS;
        Object.keys(FIELDS).forEach(f => {
            const t = S.tgt[f];
            if (t === null) return;
            if (f === 'course' && (S.loc === 'captured' || S.lnav)) return;   // LOC / NAV write the exact value themselves
            if (f === 'verticalSpeed' && S.gs === 'captured') return;   // GS idem
            if (Number(A.values[f]) !== t || A.values[f] === null) A.values[f] = t;
        });
    }
    function inputFor(field) {
        const A = ap();
        if (field === 'speed') return $('.geofs-autopilot-bar ' + (A && A.speedMode === 'mach' ? '.geofs-autopilot-mach' : '.geofs-autopilot-knots'));
        const map = { course: '.geofs-autopilot-course', altitude: '.geofs-autopilot-altitude', verticalSpeed: '.geofs-autopilot-verticalSpeed' };
        return $('.geofs-autopilot-bar ' + map[field]);
    }
    function fmt(field, v) {
        if (field === 'course') return String(Math.round(wrap360(v)) % 360).padStart(3, '0');
        if (field === 'altitude') return String(Math.max(0, Math.round(v))).padStart(5, '0');
        if (field === 'verticalSpeed') { const r = Math.round(v / 10) * 10; return (r < 0 ? '-' : '') + String(Math.abs(r)).padStart(4, '0'); }
        if (field === 'speed' && v < 5) return v.toFixed(2);
        return String(Math.round(v));
    }
    function writeDisplays() {
        Object.keys(FIELDS).forEach(f => {
            const t = S.tgt[f], inp = inputFor(f);
            if (t === null || !inp || document.activeElement === inp) return;
            const s = fmt(f, t);
            if (inp.value === s || norm(f, inp.value) === norm(f, s)) return;
            inp.value = s;
        });
    }
    function bindInputs() {
        const bar = $('.geofs-autopilot-bar');
        if (!bar || bar.__applusBound) return;
        bar.__applusBound = true;
        const readLater = (field, inp) => setTimeout(() => {
            const n = norm(field, inp.value);
            if (n === null) return;
            if (field === 'course' && S.loc === 'captured') return;
            if (field === 'course' && S.lnav) { S.lnav = false; log('NAV off: heading selected by hand'); }
            if (field === 'verticalSpeed' && S.gs === 'captured') return;
            if (field === 'verticalSpeed' && S.step) { writeDisplays(); return; }   // STEP: V/S locked at +STEP_CLIMB_VS
            if (norm(field, fmt(field, S.tgt[field] === null ? NaN : S.tgt[field])) === n) return;
            record(field, n);
            const A = ap(); if (A && A.values) A.values[field] = n;
        }, 0);
        const all = [['speed', '.geofs-autopilot-knots'], ['speed', '.geofs-autopilot-mach'], ['course', '.geofs-autopilot-course'],
                     ['altitude', '.geofs-autopilot-altitude'], ['verticalSpeed', '.geofs-autopilot-verticalSpeed']];
        all.forEach(([field, sel]) => {
            const inp = bar.querySelector(sel); if (!inp) return;
            ['change', 'wheel'].forEach(ev => inp.addEventListener(ev, () => readLater(field, inp), { passive: true }));
            inp.addEventListener('keydown', e => { if (e.key === 'Enter') readLater(field, inp); });
            inp.addEventListener('blur', () => readLater(field, inp));
            const ctl = inp.closest('.geofs-autopilot-control');
            if (ctl && !ctl.__applusBtns) {
                ctl.__applusBtns = true;
                ctl.querySelectorAll('.numberUp,.numberDown').forEach(a =>
                    a.addEventListener('click', () => readLater(field, inputFor(field) || inp)));
            }
        });
    }

    // ------------------------------------------------------------ hooks into geofs.autopilot
    // ------------------------------------------------------------ pitch guard
    // The GeoFS AP of some aircraft (Concorde, F-16) at low speed keeps pulling and lets V/S run away.
    // Then we fly the elevator ourselves: V/S target -> pitch attitude target -> elevator (PID).
    function guardTargetVs(A) {
        if (S.gs === 'captured' && S.gsVs !== null) return S.gsVs;
        const cur = altFt();
        if (S.tgt.altitude !== null && cur !== null) {
            const diff = S.tgt.altitude - cur, d = A.definition || {};
            let mag = Math.abs(Number(S.tgt.verticalSpeed));
            if (!isFinite(mag) || mag < 100) mag = Math.abs(diff >= 0 ? (d.baseClimbrate || 700) : (d.baseDescentrate || 1000));
            return Math.sign(diff) * Math.min(mag, Math.abs(diff) * CFG.PG_CAPTURE);
        }
        const t = Number(A.targetVerticalSpeed);
        return isFinite(t) ? t : 0;
    }
    // GeoFS keeps the integral of its pitch PIDs from the last engagement (e.g. "17° nose up" + "full pull").
    // Start them from the current situation instead, so the AP takes over without a jolt.
    function primePIDs(A) {
        if (!CFG.PRIME_PIDS) return;
        const P = A.PIDs, v = av(), c = window.controls;
        if (!P) return;
        const th = -(Number(v.atilt) || 0);                                   // pitch attitude, + = nose up
        const el = clamp(Number(c && c.rawPitch) || 0, -1, 1);
        const pa = P.pitchAngle, ep = P.elevatorPitch;
        if (pa && '_integral' in pa) {
            const lo = isFinite(pa._minOutput) ? pa._minOutput : -20, hi = isFinite(pa._maxOutput) ? pa._maxOutput : 20;
            pa._integral = clamp(th, lo, hi);
            pa._previousInput = Number(v.verticalSpeed) || 0; pa._previousError = 0;   // this PID works in ft/min (verified live)
        }
        if (ep && '_integral' in ep) {
            ep._integral = el;
            ep._previousInput = th; ep._previousError = 0;
        }
        let tuned = '';
        try {
            const name = String(geofs.aircraft.instance.aircraftRecord.name || '').toLowerCase();
            const list = CFG.PITCH_TUNE_AIRCRAFT || [];
            if (list.includes('*') || list.some(n => name.includes(n))) {
                const T = CFG.PITCH_TUNE;
                if (ep) { ep._kp = T.elevKp; ep._ki = T.elevKi; }
                if (pa) { pa._kp = T.vsKp; }
                tuned = ' (pitch tuning for ' + name + ')';
            }
        } catch (e) {}
        log('pitch PIDs primed: pitch', th.toFixed(1) + '°, elevator', el.toFixed(2) + tuned);
    }
    // everything that has to happen when the AP goes off (via turnOff, or when GeoFS clears .on directly)
    function apOffCleanup(why) {
        const g = S.lastG;
        const close = g && g.d <= CFG.DISARM_ON_DISCONNECT_NM;
        if (close) { S.loc = 'off'; S.gs = 'off'; }
        S.locPhase = null;
        if (S.tgt.course !== null) S.tgt.course = Math.round(S.tgt.course) % 360;
        S.gsVs = null; S.lnav = false; S.blCmd = undefined; S.op = null; S.apVals = null; S.apCmd = null; S.apThrottle = false; resetGuard(); S.vsCmd = null; S.lastVsT = 0;
        try { restoreValues(); writeDisplays(); } catch (e) {}
        log(why + (close ? ' near the runway: LOC/GS off' : ''));
    }
    function resetGuard() { S.pg = { active: false, badT: 0, I: 0, out: undefined, lastTh: null, lastT: 0 }; }
    function pitchGuard(A) {
        if (!CFG.PITCH_GUARD) return;
        const v = av(), c = window.controls;
        if (!c) return;
        const now = performance.now();
        const dt = S.pg.lastT ? clamp((now - S.pg.lastT) / 1000, 0, 0.25) : 0;
        S.pg.lastT = now;
        const vs = Number(v.verticalSpeed), th = -Number(v.atilt);          // th: + = nose up
        if (!isFinite(vs) || !isFinite(th) || dt === 0) return;
        const d = A.definition || {};
        const maxP = Number(d.maxPitchAngle) > 0 ? Number(d.maxPitchAngle) : 20;
        const minP = Number(d.minPitchAngle) < 0 ? Number(d.minPitchAngle) : -15;
        const vsT = guardTargetVs(A);

        if (!S.pg.active) {
            const bad = Math.abs(vs - vsT) > CFG.PG_VS_ERR || th > maxP + CFG.PG_PITCH_MARGIN || th < minP - CFG.PG_PITCH_MARGIN;
            S.pg.badT = bad ? S.pg.badT + dt : 0;
            if (S.pg.badT < CFG.PG_TRIGGER_S) { S.pg.lastTh = th; return; }
            S.pg.active = true;
            S.pg.I = Number(c.rawPitch) || 0;                                // start from the current elevator: no jolt
            S.pg.out = S.pg.I;
            log('pitch guard ON: V/S', Math.round(vs), 'target', Math.round(vsT), 'pitch', th.toFixed(1) + '°');
        }

        const tas = Math.max(80, Number(v.ktas) || Number(v.kias) || 200) * 101.27;   // ft/min per unit sin(gamma)
        const gamma = deg(Math.asin(clamp(vs / tas, -0.9, 0.9)));
        const gammaT = deg(Math.asin(clamp(vsT / tas, -0.9, 0.9)));
        const aoa = clamp(th - gamma, -5, 20);
        const thT = clamp(gammaT + aoa, minP, maxP);                         // attitude that gives the target V/S
        const q = S.pg.lastTh === null ? 0 : (th - S.pg.lastTh) / dt;
        S.pg.lastTh = th;
        const e = thT - th;
        S.pg.I = clamp(S.pg.I + CFG.PG_KI * e * dt, -1, 1);
        const raw = clamp(S.pg.I + CFG.PG_KP * e - CFG.PG_KD * q, -1, 1);
        S.pg.out = S.pg.out + clamp(raw - S.pg.out, -CFG.PG_RATE * dt, CFG.PG_RATE * dt);
        c.rawPitch = S.pg.out;
        c.pitch = S.pg.out;
        if (S.apCmd) { S.apCmd.rawPitch = S.pg.out; S.apCmd.pitch = S.pg.out; }
        else S.apCmd = { rawPitch: S.pg.out, pitch: S.pg.out };
    }

    let origSetMode = null, origTurnOn = null, origTurnOff = null, origUpdate = null;
    const MY = {};

    // ---- vertical intent: you decide climb/descent with V/S; ALT is only the level-off altitude
    //  V/S 0                       -> hold the altitude you were at when V/S became 0 (changing ALT alone does nothing)
    //  V/S towards ALT             -> fly that V/S, level off at ALT, then V/S goes to 0 by itself (like a real AP)
    //  V/S away from ALT           -> just fly that V/S (no sign flipping)
    function haglFt() { const h = Number(av().haglFeet); return isFinite(h) ? h : (altFt() || 0); }
    // smoother V/S changes high up: below VS_SMOOTH_BELOW_AGL as before (take-off / approach), above it gentle
    function vsSlewHere(lowSlew) {
        const h = haglFt(), lo = CFG.VS_SMOOTH_FROM_AGL, hi = CFG.VS_SMOOTH_FULL_AGL;
        if (!(lowSlew > 0)) lowSlew = 1e9;
        if (h <= lo) return lowSlew;
        const f = clamp((h - lo) / Math.max(1, hi - lo), 0, 1);
        return lowSlew * (1 - f) + CFG.VS_SMOOTH_SLEW * f;
    }
    function verticalIntent(A) {
        const cur = altFt() || 0, now = performance.now();
        const vsUser = Number(S.tgt.verticalSpeed) || 0, alt = S.tgt.altitude;
        if (S.vsHoldAlt === undefined || S.vsHoldAlt === null) S.vsHoldAlt = cur;
        if (Math.abs(vsUser) < 50 && !(Math.abs(S.vsPrevUser || 0) < 50)) S.vsHoldAlt = cur;   // V/S just set to 0: hold here
        S.vsPrevUser = vsUser;
        // smoothed V/S (only high up; low down it follows at once)
        const dt = S.viT ? clamp((now - S.viT) / 1000, 0, 0.25) : 0;
        S.viT = now;
        if (S.vsSm === undefined || S.vsSm === null) S.vsSm = Number(av().verticalSpeed) || 0;
        const rate = vsSlewHere(0);
        S.vsSm = rate > 1e8 ? vsUser : S.vsSm + clamp(vsUser - S.vsSm, -rate * dt, rate * dt);
        if (S.step) {
            const diffS = alt - cur;
            if (diffS > 20) {
                // smooth step climb: V/S builds up gently to STEP_CLIMB_VS and is eased off again before the new level
                if (!(S.stepVs >= 0)) S.stepVs = clamp(Number(av().verticalSpeed) || 0, 0, CFG.STEP_CLIMB_VS);
                const ease = Math.min(CFG.STEP_CLIMB_VS, Math.sqrt(120 * CFG.STEP_EASE_FPM_S * diffS), 4 * diffS);
                const want = Math.max(0, ease);
                const up = CFG.STEP_EASE_FPM_S * dt;
                S.stepVs += clamp(want - S.stepVs, -2 * up, up);           // easing off may go a bit quicker than building up
                return { mode: 'toward', alt, vs: Math.max(1, S.stepVs) };
            }
            S.stepVs = null;
            if (diffS < -20 && !(S.stepHoldAlt > 0)) S.stepHoldAlt = cur;            // ALT below you: cruise where you are
            if (diffS >= -20) S.stepHoldAlt = null;
            const ha = S.stepHoldAlt > 0 ? S.stepHoldAlt : alt;
            return { mode: 'hold', alt: ha, vs: Math.sign((ha - cur) || 1) * CFG.ALT_HOLD_VS };
        }
        if (Math.abs(vsUser) < 50) {
            const d = S.vsHoldAlt - cur;
            return { mode: 'hold', alt: S.vsHoldAlt, vs: Math.sign(d || 1) * CFG.ALT_HOLD_VS };
        }
        const diff = alt - cur;
        if (Math.sign(vsUser) === Math.sign(diff) && Math.abs(diff) > 20) {
            S.viToward = true;
            return { mode: 'toward', alt, vs: S.vsSm };
        }
        // reached / passed the selected altitude while flying towards it -> level off there, V/S back to 0
        if (S.viToward && (Math.abs(diff) <= 20 || Math.sign(vsUser) !== Math.sign(diff))) {
            S.viToward = false;
            S.tgt.verticalSpeed = 0; S.vsPrevUser = 0; S.vsHoldAlt = alt; S.vsSm = 0;
            A.values.verticalSpeed = 0; try { writeDisplays(); } catch (e) {}
            log('ALT', alt, 'reached: V/S 0, holding it');
            return { mode: 'hold', alt, vs: Math.sign(diff || 1) * CFG.ALT_HOLD_VS };
        }
        return { mode: 'away', alt: cur + Math.sign(vsUser) * 20000, vs: S.vsSm };
    }

    // STEP: GeoFS does not apply waypoint values itself while our NAV flies, so the waypoint's own ALT is read
    // (geofs.flightPlan.waypointArray[i].alt, a string like "23000", "" when empty) when it becomes the active one
    function stepClimbFor(wp, idx) {
        if (!S.step || !wp) return;
        const key = idx + '|' + wp.lat + '|' + wp.lon;
        if (S.stepDone === key) return;
        S.stepDone = key;
        const alt = fpNum(wp.alt);
        if (alt === null || alt <= 0) return;
        const A = ap(); if (!A || !A.values) return;
        const curT = S.tgt.altitude !== null ? S.tgt.altitude : (altFt() || 0);
        if (alt > curT + 50 && alt > (altFt() || 0) + 100) {
            S.tgt.altitude = norm('altitude', alt); A.values.altitude = S.tgt.altitude;
            writeDisplays();
            log('STEP climb to', S.tgt.altitude, 'ft at +' + CFG.STEP_CLIMB_VS + ' fpm (waypoint #' + (idx + 1) + ')');
        } else log('STEP: waypoint #' + (idx + 1) + ' ALT', alt, 'not higher - ignored (no step descents)');
    }
    // a setter value that equals an ALT / SPD typed in the flight plan, without you touching the AP panel, is the
    // flight plan (GeoFS applies them e.g. on a direct-to, and the speed repeatedly)
    function setStep(on) {
        const A = ap();
        S.step = !!on; S.stepDone = null;
        const cur = Math.round((altFt() || 0) / 10) * 10;
        if (S.step) {
            S.tgt.verticalSpeed = CFG.STEP_CLIMB_VS;
            if (S.tgt.altitude === null || S.tgt.altitude < cur - 50) S.tgt.altitude = norm('altitude', cur);   // never a descent
        } else { S.tgt.verticalSpeed = 0; S.vsHoldAlt = altFt(); S.vsPrevUser = 0; }
        if (A && A.values) { A.values.verticalSpeed = S.tgt.verticalSpeed; if (S.tgt.altitude !== null) A.values.altitude = S.tgt.altitude; }
        const inp = inputFor('verticalSpeed');
        if (inp) { inp.readOnly = S.step; inp.style.opacity = S.step ? '0.55' : ''; inp.title = S.step ? 'Locked by STEP' : ''; }
        writeDisplays();
        log('STEP climbs', S.step ? 'on: V/S locked at +' + CFG.STEP_CLIMB_VS + ', climbs only to a higher flight-plan ALT' : 'off: V/S free again (holding the present altitude)');
    }
    S.setStep = on => setStep(on);   // console: GEOFS_APPLUS.setStep(true)
    function fpNum(x) { const n = parseFloat(String(x === undefined || x === null ? '' : x).replace(/[^0-9.\-]/g, '')); return isFinite(n) ? n : null; }
    function fpValueMatch(f, v) {
        const n = Number(v); if (!isFinite(n)) return false;
        const key = f === 'altitude' ? 'alt' : f === 'speed' ? 'spd' : null;
        if (!key) return false;
        return fpWaypoints().some(w => { const x = fpNum(w[key]); return x !== null && x > 0 && Math.abs(x - n) < (n < 5 ? 0.005 : 0.5); });
    }
    // a setter call is the flight plan applying a waypoint's values when it comes right after the active waypoint
    // changed (GeoFS's own or our NAV sequencing) and you did not just touch the AP panel
    function fpActivationCall() {
        if (!CFG.FP_VALUES_ARE_NOTES) return false;
        const now = performance.now();
        if (now - (S.userPanelT || -1e9) < 1500) return false;                 // you are using the AP panel
        let changed = false;
        try { if (S.fpSelLast !== undefined) { const sel = fpSelectedIndex(fpWaypoints()); changed = (sel ? sel.ref : null) !== S.fpSelLast; } } catch (e) {}
        return changed || (S.fpSelSeen && now - (S.fpSelT || -1e9) < 1500) || now - (S.lnavSeqT || -1e9) < 1500;
    }
    if (typeof document.addEventListener === 'function') ['pointerdown', 'mousedown', 'wheel', 'keydown', 'input', 'change'].forEach(ev =>
        document.addEventListener(ev, e => {
            try { if (e.target && e.target.closest && e.target.closest('.geofs-autopilot-bar')) S.userPanelT = performance.now(); } catch (x) {}
        }, true));

    // ---- bank limit: GeoFS banks in proportion to the heading error, so a big heading change (or the stronger roll
    // gains) can bank far past what the aircraft should. GeoFS only ever gets a heading error that keeps the bank
    // within the limit; the limit adapts to the measured bank, so it works whatever GeoFS's own gains are.
    // BANK selector (like Boeing's bank angle knob): AUTO or a fixed max bank for HDG turns. NAV and LOC stay automatic.
    const BANK_STEPS = [0, 10, 15, 20, 25, 30];                       // 0 = AUTO
    function bankSel() {
        if (S.bankSel === undefined) { S.bankSel = 0; try { const v = Number(localStorage.getItem('applus_bank')); if (BANK_STEPS.indexOf(v) >= 0) S.bankSel = v; } catch (e) {} }
        return S.bankSel;
    }
    function cycleBank(dir) {
        const i = BANK_STEPS.indexOf(bankSel());
        S.bankSel = BANK_STEPS[(i + dir + BANK_STEPS.length) % BANK_STEPS.length];
        try { localStorage.setItem('applus_bank', String(S.bankSel)); } catch (e) {}
        log('BANK', S.bankSel ? 'max ' + S.bankSel + '° in HDG' : 'AUTO');
    }
    function bankLimitDeg(A) {
        const d = (A && A.definition) || {};
        const m = Number(d.maxBankAngle) > 0 ? Number(d.maxBankAngle) : 25;
        if (S.loc !== 'off') return Math.min(m, CFG.MAX_BANK_DEG);
        if (!S.lnav && bankSel() > 0) return Math.min(m, bankSel());   // HDG with a selected bank
        if (S.lnav) return Math.min(m, CFG.MAX_BANK_DEG, navBankDeg());      // NAV: the bank its turns are planned with
        return Math.min(m, turnBankDeg());
    }
    // GeoFS does not turn every aircraft as fast as its bank says (no rudder coordination: it slips). turnK = measured
    // turn rate / physical turn rate for that bank. Learnt per aircraft in steady turns, remembered between flights.
    function tasMs() {
        const v = av(); const t = Number(v.ktas);
        return Math.max(60, t > 30 ? t : groundSpeedKts()) * 0.514444;
    }
    function turnK() {
        const name = acName() || '?';
        if (!S.turnK) { S.turnK = {}; try { S.turnK = JSON.parse(localStorage.getItem('applus_turnk') || '{}') || {}; } catch (e) {} }
        const k = Number(S.turnK[name]);
        return k > 0 ? clamp(k, 0.3, 1.5) : 1;
    }
    function learnTurnK(dt) {
        const now = performance.now(), ph = planeHeading(), bank = Math.abs(Number(av().aroll) || 0);
        if (ph === null) return;
        if (!S.tkS || now - S.tkS.t > 3000) { S.tkS = { t: now, h: ph, b: bank, n: 0, bs: 0 }; return; }
        S.tkS.n++; S.tkS.bs += bank;
        const el = (now - S.tkS.t) / 1000;
        if (el < 2) return;
        const rate = Math.abs(angDiff(ph, S.tkS.h)) / el, bAvg = S.tkS.bs / S.tkS.n;
        const steady = Math.abs(bank - S.tkS.b) < 2 && bAvg > 6 && bAvg < 40;
        S.tkS = { t: now, h: ph, b: bank, n: 0, bs: 0 };
        if (!steady) return;
        const phys = deg(9.81 * Math.tan(rad(bAvg)) / tasMs());
        if (!(phys > 0.2)) return;
        const name = acName() || '?', k0 = turnK();
        const k = clamp(k0 + (rate / phys - k0) * 0.4, 0.3, 1.5);        // settles within one or two turns
        S.turnK[name] = Math.round(k * 1000) / 1000;
        if (Math.abs(k - k0) > 0.05 || !S.tkLogged) { S.tkLogged = true; log('turn rate factor', name + ':', k.toFixed(2), '(' + rate.toFixed(2) + '°/s at', bAvg.toFixed(0) + '° bank)'); }
        S.tkSaveT = S.tkSaveT || 0;
        if (now - S.tkSaveT > 10000) { S.tkSaveT = now; try { localStorage.setItem('applus_turnk', JSON.stringify(S.turnK)); } catch (e) {} }
    }
    // bank for a turn at TURN_RATE_DEG_S at the present speed (corrected for how fast GeoFS really turns this aircraft)
    function navBankDeg() { return turnBankDeg(CFG.NAV_TURN_RATE_DEG_S, CFG.NAV_TURN_BANK); }
    function turnBankDeg(rateDeg, cap) {
        const v = tasMs();
        const b = deg(Math.atan(v * rad(rateDeg || CFG.TURN_RATE_DEG_S) / (9.81 * turnK())));
        let max = Math.min(CFG.MAX_BANK_DEG, cap || 99);
        const alt = altFt();
        if (alt !== null && alt > CFG.TURN_BANK_HIGH_FROM_FT) {
            const f = clamp((alt - CFG.TURN_BANK_HIGH_FROM_FT) / Math.max(1, CFG.TURN_BANK_HIGH_FULL_FT - CFG.TURN_BANK_HIGH_FROM_FT), 0, 1);
            // TURN_BANK_HIGH is what a real airliner uses; an aircraft that GeoFS turns slower may bank more to get the same turn
            const high = clamp(deg(Math.atan(Math.tan(rad(CFG.TURN_BANK_HIGH)) / turnK())), CFG.TURN_BANK_HIGH, 25);
            max = Math.min(max, max + (high - max) * f);
        }
        return clamp(b, Math.min(CFG.TURN_BANK_MIN, max), max);
    }
    // how much the heading error fed to GeoFS is enlarged, so every aircraft settles on a heading in ~TURN_SETTLE_S
    function hdgLoopGain() {
        if (!CFG.BANK_LIMIT) return 1;
        let ratio = 2; try { const r0 = Number(geofs.autopilot.definition.targetBankAngleRatio); if (r0 > 0) ratio = r0; } catch (e) {}
        const g = (S.blGain && S.blGain[acName() || '?']) || ratio;
        const tauNat = tasMs() / (9.81 * turnK() * Math.max(0.3, g));
        return clamp(tauNat / CFG.TURN_SETTLE_S, 1, 4);
    }
    function bankLimitedCourse(A, target) {
        const t = Number(target), ph = planeHeading();
        if (!isFinite(t) || ph === null) return target;
        const now = performance.now();
        const dt = S.blT ? clamp((now - S.blT) / 1000, 0, 0.25) : 0; S.blT = now;
        learnTurnK(dt);
        const lim = bankLimitDeg(A);
        let ratio = 2; try { if (Number(A.definition.targetBankAngleRatio) > 0) ratio = Number(A.definition.targetBankAngleRatio); } catch (e) {}
        // how much bank GeoFS gives per degree of heading error: starts at the aircraft's own ratio and is only
        // corrected slowly, in a steady turn at the limit (no fast feedback - that made the bank pump up and down)
        const name = acName() || '?';
        S.blGain = S.blGain || {};
        if (!(S.blGain[name] > 0)) S.blGain[name] = ratio;
        const bank = Math.abs(Number(av().aroll) || 0);
        const rr = S.blLastBank !== undefined && dt > 0 ? Math.abs(bank - S.blLastBank) / dt : 99;
        S.blLastBank = bank;
        // the limit itself moves smoothly (it depends on speed and altitude)
        S.blLim = S.blLim > 0 ? S.blLim + clamp(lim - S.blLim, -1 * dt, 1 * dt) : lim;
        S.blE = S.blLim / Math.max(0.3, S.blGain[name]);            // heading error that gives exactly the limit
        // slow safety net in case GeoFS gives more bank than its ratio says: steadily too steep -> feed less (never fast)
        S.blOverT = bank > S.blLim + 1.5 && rr < 1 ? (S.blOverT || 0) + dt : 0;
        if (S.blOverT > 2) S.blGain[name] = Math.min(ratio * 3, S.blGain[name] * (1 + 0.15 * dt));
        const err = angDiff(t, ph);
        // GeoFS rolls out proportionally (bank = ratio x heading error). On a slow-turning aircraft that roll-out takes
        // ~25 s and it drifts wide; feeding a larger error makes it settle in ~TURN_SETTLE_S (LOC's turn plan accounts for it).
        const G = hdgLoopGain();
        const want = clamp(err * G, -S.blE, S.blE);                  // heading error that gives at most the limit
        // roll-in: the fed error (= bank) may only grow ROLL_RATE_DEG_S per second; shrinking (roll-out) is immediate
        const maxStep = (S.lnav ? CFG.NAV_ROLL_RATE_DEG_S : CFG.ROLL_RATE_DEG_S) / Math.max(0.5, S.blGain[name]) * dt;
        // on engage: start from the bank the aircraft already has, so a turn in progress isn't rolled out first
        if (S.blCmd === undefined) S.blCmd = Math.sign(want) * Math.min(Math.abs(want), bank / Math.max(0.5, S.blGain[name]));
        let cmd = S.loc !== 'off' ? want : S.blCmd;
        if (Math.sign(want) !== Math.sign(cmd) && Math.abs(cmd) > 0.01) cmd = Math.sign(cmd) * Math.max(0, Math.abs(cmd) - maxStep * 2);   // reverse: roll back through wings level
        else if (Math.abs(want) > Math.abs(cmd)) cmd = Math.sign(want) * Math.min(Math.abs(want), Math.abs(cmd) + maxStep);
        else cmd = want;
        if (Math.abs(cmd) < 0.01) cmd = want === 0 ? 0 : Math.sign(want) * Math.min(Math.abs(want), maxStep);
        S.blCmd = cmd;
        S.blFed = Math.abs(cmd);
        if (Math.abs(cmd - err) < 0.01) return target;               // nothing to change
        if (Math.abs(err) > S.blE && !S.blLogged) { S.blLogged = true; log('bank limit active: HDG/NAV turn at', CFG.TURN_RATE_DEG_S + '°/s, now max', lim.toFixed(0) + '° bank (LOC ' + CFG.MAX_BANK_DEG + '°)'); }
        return wrap360(ph + cmd);
    }

    function hookAutopilot() {
        const A = ap();
        if (!A || S.hooked || typeof A.turnOn !== 'function' || !A.values) return;
        S.hooked = true;

        Object.keys(FIELDS).forEach(f => { S.tgt[f] = norm(f, A.values[f]); });

        Object.keys(FIELDS).forEach(f => {
            const o = A[FIELDS[f]];
            if (typeof o !== 'function') return;
            A[FIELDS[f]] = function (v) {
                // flight-plan waypoint values (ALT / SPD / V/S) are notes only: ignored when a waypoint becomes active
                if (f === 'verticalSpeed' && S.step && !S.inTurnOn) { writeDisplays(); return; }   // STEP: V/S is locked
                if (f !== 'course' && !S.inTurnOn && CFG.FP_VALUES_ARE_NOTES) {
                    const userNow = performance.now() - (S.userPanelT || -1e9) < 1500;
                    if (!userNow && (fpActivationCall() || fpValueMatch(f, v))) {
                        if (S.fpIgnLog !== f + v) { S.fpIgnLog = f + v; log('flight plan', f, v, 'ignored (waypoint values are notes only)'); }
                        writeDisplays();
                        return;
                    }
                }
                const r = o.apply(this, arguments);
                if (!S.inTurnOn) record(f, (v !== undefined && v !== null && v !== '' && isFinite(Number(v))) ? v : (this.values ? this.values[f] : null));
                return r;
            };
        });

        origSetMode = A.setMode;
        A.setMode = MY.setMode = function (mode) {
            if (String(mode).toUpperCase() === 'NAV') {
                if (!startLNAV()) { const b = $('.geofs-autopilot-NAV'); if (b) { b.style.outline = '2px solid #ff4a3d'; setTimeout(() => b.style.outline = '', 500); } }
                return origSetMode.call(this, 'HDG');
            }
            // NAV only ends when YOU press HDG (or type a heading); GeoFS itself switching to HDG when the
            // flight plan moves to the next waypoint no longer turns NAV off
            if (S.lnav && performance.now() - (S.userHdgT || -1e9) > 800) return origSetMode.call(this, 'HDG');
            if (S.lnav) log('NAV off: HDG selected');
            S.lnav = false;
            return origSetMode.apply(this, arguments);
        };

        origTurnOn = A.turnOn;
        A.turnOn = MY.turnOn = function () {
            // a disconnect button that fires twice (press + release, or a double click) would switch the AP straight
            // back on: an engage within AP_REENGAGE_BLOCK_S of a disconnect is ignored
            if (S.apOffT && performance.now() - S.apOffT < CFG.AP_REENGAGE_BLOCK_S * 1000) {
                log('AP engage ignored: came', ((performance.now() - S.apOffT) / 1000).toFixed(1) + ' s after a disconnect (button fired twice?)');
                return;
            }
            const keep = Object.assign({}, S.tgt), wasSet = Object.assign({}, S.set);
            S.inTurnOn = true;
            let r;
            try { r = origTurnOn.apply(this, arguments); } finally { S.inTurnOn = false; }
            try {
                Object.keys(FIELDS).forEach(f => {
                    let v;
                    if (wasSet[f] && keep[f] !== null) v = keep[f];
                    else if (f === 'verticalSpeed') v = Math.round((Number(av().verticalSpeed) || 0) / 100) * 100;
                    else if (f === 'altitude') v = Math.round((Number(this.values.altitude) || altFt() || 0) / 100) * 100;
                    else if (f === 'course') v = norm('course', this.values.course !== null && this.values.course !== undefined ? this.values.course : planeHeading());
                    else v = norm('speed', this.values.speed !== null && this.values.speed !== undefined ? this.values.speed : av().kias);
                    if (v === null || v === undefined || !isFinite(v)) return;
                    S.tgt[f] = norm(f, v); S.set[f] = true;
                    this.values[f] = S.tgt[f];
                });
            } catch (e) { console.warn('[AP+] engage restore failed', e); }
            S.apThrottle = false; S.apThr = null; S.lastFrame = 0; resetGuard(); S.vsCmd = null; S.lastVsT = 0;
            if (concordeMode()) { try { primePIDs(this); } catch (e) { console.warn('[AP+] prime PIDs', e); } }
            log(concordeMode() ? 'Concorde mode' : 'classic mode (GeoFS pitch logic)');
            S.apVals = null; S.sm = null; S.vsHoldAlt = altFt(); S.vsPrevUser = undefined; S.vsSm = null; S.viToward = false; S.cem = { n: 0 }; S.engageT = performance.now(); S.userElev = {}; S.engageFrames = 0; S.engageF = null; S.op = null;
            writeDisplays();
            log('AP engaged with', Object.assign({}, S.tgt));
            S.wasOn = true;
            return r;
        };

        origTurnOff = A.turnOff;
        A.turnOff = MY.turnOff = function () {
            // disconnect FIRST and always: nothing of ours may ever stand between the button and the AP going off
            let r;
            try { r = origTurnOff.apply(this, arguments); }
            catch (e) { console.warn('[AP+] GeoFS turnOff failed, forcing AP off', e); try { this.on = false; } catch (e2) {} }
            S.apOffT = performance.now(); S.wasOn = false;
            try { apOffCleanup('AP disengaged'); } catch (e) { console.warn('[AP+] disengage cleanup', e); }
            return r;
        };

        origUpdate = A.update;
        A.update = MY.update = function () {
            restoreValues();
            if (this.on) { try { navFrame(this); } catch (e) { console.warn('[AP+] nav frame', e); } }
            let savedAlt = null;
            if (this.on && S.gs === 'captured' && S.gsVs !== null) {
                savedAlt = this.values.altitude;
                const cur = altFt() || 0;
                // selected altitude itself is untouched; too low -> hold the present altitude, never climb
                this.values.altitude = S.gsVs > -50 ? Math.round(cur) : cur - 5000;
            }
            // V/S decides IF the aircraft climbs or descends, ALT only where it levels off (see verticalIntent)
            let savedVs;
            const gsActive = S.gs === 'captured' && S.gsVs !== null;
            if (gsActive) { S.vsCmd = S.gsVs; S.lastVsT = performance.now(); }   // hand back smoothly after GS
            const VI = this.on && !gsActive && S.tgt.altitude !== null ? verticalIntent(this) : null;
            if (VI && !concordeMode()) {
                // classic mode: GeoFS gets an altitude/V/S pair that makes it do exactly what the intent says
                savedAlt = this.values.altitude; savedVs = this.values.verticalSpeed;
                this.values.altitude = VI.alt;
                this.values.verticalSpeed = VI.vs;
            }
            if (this.on && !gsActive && S.tgt.altitude !== null && concordeMode()) {
                const cur = altFt();
                if (cur !== null) {
                    const diff = VI ? VI.alt - cur : S.tgt.altitude - cur;
                    const mag = VI ? Math.abs(VI.vs) : Math.abs(Number(this.values.verticalSpeed)) || 700;
                    {
                    // smooth capture: never more V/S than can be removed at ALT_CAPTURE_DECEL before reaching the altitude
                    const profile = Math.sqrt(120 * CFG.ALT_CAPTURE_DECEL * Math.abs(diff));
                    let want = Math.sign(diff) * Math.min(mag, profile, CFG.ALT_HOLD_GAIN * Math.abs(diff));   // linear in the last ~100 ft: no chatter at the altitude
                    if (VI && VI.mode === 'away') want = VI.vs;                // climbing/descending away from ALT: just the V/S
                    const now = performance.now();
                    const dts = S.lastVsT ? clamp((now - S.lastVsT) / 1000, 0, 0.25) : 0;
                    S.lastVsT = now;
                    if (S.vsCmd === null || dts === 0) {
                        // start from the present V/S, but never from one that points away from the altitude or exceeds the selected V/S
                        let v0 = Number(av().verticalSpeed) || 0;
                        if (!(VI && VI.mode === 'away') && Math.sign(v0) !== Math.sign(diff) && Math.abs(diff) > 200) v0 = 0;
                        S.vsCmd = clamp(v0, -Math.max(mag, 1000), Math.max(mag, 1000));
                    }
                    const slew = Math.sign(S.vsCmd) !== Math.sign(want) && Math.abs(S.vsCmd) > 300 ? CFG.VS_SLEW * 3 : vsSlewHere(CFG.VS_SLEW);
                    S.vsCmd += clamp(want - S.vsCmd, -slew * dts, slew * dts);
                    savedVs = this.values.verticalSpeed;
                    this.values.verticalSpeed = S.vsCmd;
                    }
                }
            }
            const c = window.controls;
            // snapshot every numeric control value, so we know exactly what the AP itself writes this frame
            const before = {};
            if (c) for (const k in c) if (typeof c[k] === 'number') before[k] = c[k];
            let r;
            if (this.on) applySensitivity(this);
            let savedCrs;
            let savedMaxBank;
            if (this.on && CFG.BANK_LIMIT) {
                savedCrs = this.values.course; this.values.course = bankLimitedCourse(this, savedCrs);
                // GeoFS clamps its target bank to definition.maxBankAngle: let it clamp at our limit too (no feedback needed)
                try { if (this.definition && S.blLim > 0 && Number(this.definition.maxBankAngle) > S.blLim) { savedMaxBank = this.definition.maxBankAngle; this.definition.maxBankAngle = S.blLim; } } catch (e) {}
            }
            try { r = origUpdate.apply(this, arguments); }
            finally {
                if (savedCrs !== undefined) this.values.course = savedCrs;
                if (savedMaxBank !== undefined) this.definition.maxBankAngle = savedMaxBank;
                if (savedAlt !== null) this.values.altitude = savedAlt;
                if (savedVs !== undefined) this.values.verticalSpeed = savedVs;
            }
            if (c && this.on) {
                // every control the AP has written during this engagement keeps the AP's latest value
                // (also in frames where its output did not change), controls it never writes stay untouched
                if (!S.apVals) { S.apVals = {}; S.apValsT = performance.now(); S.apKeysLogged = false; }
                // trim is not overridden: your trim (and Trim Override) must keep working with the AP on
                for (const k in before) if (typeof c[k] === 'number' && c[k] !== before[k] && !/trim/i.test(k)) S.apVals[k] = c[k];
                if (!S.apKeysLogged && performance.now() - S.apValsT > 2000) {
                    S.apKeysLogged = true; log('AP writes:', Object.keys(S.apVals).join(', ') || '(nothing)');
                }
                const cmd = Object.assign({}, S.apVals);
                if (!CFG.OVERRIDE_THROTTLE) delete cmd.throttle;
                classicEngageMatch(this, c, before, cmd);
                smoothOutputs(c, before, cmd);
                engageBlend(this, c, before, cmd);
                try { ownPitch(this, c, before, cmd); } catch (e) { console.warn('[AP+] own pitch', e); }
                S.apCmd = Object.keys(cmd).length ? cmd : null;     // only what the AP actually changed
                if (CFG.OVERRIDE_THROTTLE && typeof cmd.throttle === 'number') S.apThr = cmd.throttle;
                spreadThrottle(c);
                try { pitchGuard(this); } catch (e) { console.warn('[AP+] pitch guard', e); }
            } else { S.apCmd = null; S.apThr = null; S.apVals = null; S.sm = null; }
            return r;
        };

        if (A.UI && typeof A.UI.update === 'function') {
            const o = A.UI.update;
            A.UI.update = function () { restoreValues(); const r = o.apply(this, arguments); writeDisplays(); return r; };
        }
        log('autopilot hooked, frozen values', Object.assign({}, S.tgt));
    }

    // bumpless engage: first the AP's elevator is matched to your input (its integral absorbs the difference,
    // so trim/stick held at the moment of engaging is kept), then the output blends to the AP's own command
    function engageBlend(A, c, before, cmd) {
        // bumpless engage (v1.4.9): GeoFS scales the elevator PID output before it reaches controls.pitch
        // (factor ~0.5 at 200 kts, speed dependent). Priming the PID with the raw stick value was therefore wrong
        // (nose drop or pull). For the first frames we measure that factor and set the PID integral so that its
        // output equals the stick you were holding; from there the AP continues smoothly on its own.
        if (!CFG.ENGAGE_BLEND || !S.engageT) return;
        if (S.engageFrames >= CFG.ENGAGE_MATCH_FRAMES) { S.engageT = null; return; }
        S.engageFrames++;
        const ep = A.PIDs && A.PIDs.elevatorPitch;
        const k = typeof cmd.pitch === 'number' ? 'pitch' : (typeof cmd.rawPitch === 'number' ? 'rawPitch' : null);
        if (!k || !ep || !('_integral' in ep) || typeof before[k] !== 'number') return;
        if (S.userElev[k] === undefined) S.userElev[k] = before[k];
        const u = S.userElev[k];
        const out = clamp(ep._kp * (ep._setPoint - ep._previousInput) + ep._integral, -1, 1);
        let f = Math.abs(out) > 0.02 ? cmd[k] / out : (S.engageF || 1);
        if (!isFinite(f) || f < 0.1 || f > 5) f = S.engageF || 1;
        S.engageF = f;
        ep._integral = clamp(ep._integral + (u - cmd[k]) / f, -1, 1);
        if (S.engageFrames === 1) log('engage: stick', u.toFixed(3), 'AP wanted', cmd[k].toFixed(3), 'output scale', f.toFixed(2));
        cmd[k] = u; c[k] = u;
        if (k === 'pitch' && typeof cmd.rawPitch === 'number') { cmd.rawPitch = before.rawPitch; c.rawPitch = before.rawPitch; }
    }

    // ---- pitch response model: q (deg/s) ~= Kq * (elevator - trim), Kq scales with (speed/220)^2
    // measured on the Concorde: 0.22 elevator above trim -> ~11 deg/s, so Kq ~ 50 at 220 kts
    const PM = { mult: 1, kq: null, name: '', lastT: 0, lastTh: null, q: 0, eLag: 0, n: 0, mx: 0, my: 0, vx: 0, cxy: 0, vy: 0, saveT: 0 };
    function concordeMode() { const n = acName(); return (CFG.CONCORDE_MODE || []).some(k => k === '*' || n.includes(k)); }
    function acName() { try { return String(geofs.aircraft.instance.aircraftRecord.name || '').toLowerCase(); } catch (e) { return ''; } }
    function kqDefault(name) {
        for (const k in CFG.OP_KQ) if (k !== 'default' && name.includes(k)) return CFG.OP_KQ[k];
        return CFG.OP_KQ.default;
    }
    function kqStore() { try { return JSON.parse(localStorage.getItem('applus_kq2') || '{}'); } catch (e) { return {}; } }
    function kq220() {
        const name = acName();
        if (PM.name !== name) {
            PM.name = name; PM.n = 0; PM.mx = PM.my = PM.vx = PM.cxy = PM.vy = 0;
            const st = kqStore()[name];
            const kd = kqDefault(name);
            PM.kq = isFinite(st) && st > 0 ? clamp(st, kd * 0.5, kd * 3) : kd;
            PM.mult = 1;
        }
        return PM.kq;
    }
    function airborne(v) {
        const h = Number(v.haglFeet);
        if (isFinite(h)) return h > 30;
        try { return !geofs.aircraft.instance.groundContact; } catch (e) { return true; }
    }
    // runs every animation frame: measures pitch rate and (when there is enough elevator movement) learns Kq
    function pitchMonitor() {
        try {
            const v = av(), c = window.controls, now = performance.now();
            const th = -Number(v.atilt);
            if (!c || !isFinite(th)) return;
            const dt = PM.lastT ? (now - PM.lastT) / 1000 : 0;
            PM.lastT = now;
            if (dt <= 0 || dt > 0.25 || PM.lastTh === null) { PM.lastTh = th; PM.eLag = Number(c.pitch) || 0; return; }
            PM.q += ((th - PM.lastTh) / dt - PM.q) * Math.min(1, dt / CFG.OP_Q_FILTER_S);
            PM.lastTh = th;
            const e = Number(c.pitch) || 0;
            PM.eLag += (e - PM.eLag) * Math.min(1, dt / 0.3);              // the aircraft answers the elevator with a short lag
            const kias = Number(v.kias) || 0;
            const K0 = kq220();
            const Aon = ap() && ap().on;
            if (!CFG.OP_LEARN || Aon || kias < 100 || !airborne(v)) return;   // learn from your own flying only (closed loop would bias it)
            // exponentially weighted regression of q on elevator (normalised for speed), ~4 s memory
            const x = PM.eLag * Math.pow(kias / 220, 2), y = PM.q, w = Math.min(1, dt / 4);
            PM.n = Math.min(PM.n + dt, 10);
            const dx = x - PM.mx, dy = y - PM.my;
            PM.mx += w * dx; PM.my += w * dy;
            PM.vx = (1 - w) * (PM.vx + w * dx * dx);
            PM.vy = (1 - w) * (PM.vy + w * dy * dy);
            PM.cxy = (1 - w) * (PM.cxy + w * dx * dy);
            if (PM.n < 3 || PM.vx < 0.03 * 0.03) return;                    // not enough elevator movement to learn from
            const r = PM.cxy / Math.sqrt(PM.vx * PM.vy || 1e-9);
            const k = PM.cxy / PM.vx;
            if (r < 0.8 || !(k > 10 && k < 400)) return;
            const kd = kqDefault(PM.name);
            PM.kq = clamp(PM.kq + (k - PM.kq) * Math.min(1, dt / 3), kd * 0.5, kd * 3);
            if (now - PM.saveT > 5000) {
                PM.saveT = now;
                const st = kqStore(); st[PM.name] = Math.round(PM.kq * 10) / 10;
                try { localStorage.setItem('applus_kq2', JSON.stringify(st)); } catch (e) {}
            }
        } catch (e) {}
    }
    (function loop() { pitchMonitor(); try { maneuverCheck(); } catch (e) {} try { syncIndicator(); } catch (e) { if (!S.syncErr) { S.syncErr = String(e); console.warn('[AP+] sync indicator', e); } } requestAnimationFrame(loop); })();

    function setElev(c, cmd, x) {
        cmd.pitch = x; c.pitch = x;
        if (typeof c.rawPitch === 'number') { cmd.rawPitch = x; c.rawPitch = x; }
    }
    // own V/S -> pitch -> pitch-rate -> elevator control.
    // Engage: the trim is estimated from your elevator and pitch rate, your pitch rate is taken over and faded out
    // (so a pull at the moment of engaging stops smoothly instead of continuing), then V/S is followed.
    function ownPitch(A, c, before, cmd) {
        if (!CFG.OWN_PITCH) return;
        const nm = acName();
        if (!concordeMode()) { S.op = null; return; }
        void nm;
        const v = av(), now = performance.now();
        const th = -Number(v.atilt), vs = Number(v.verticalSpeed) || 0;
        if (!isFinite(th)) return;
        const kias = Math.max(80, Number(v.kias) || 0);
        const tas = Math.max(80, Number(v.ktas) || kias);
        const Kq = Math.max(5, kq220() * PM.mult * Math.pow(kias / 220, 2));   // mult > 1 = gains lowered by the guard
        const q = PM.q;
        const d = A.definition || {};
        const maxP = Number(d.maxPitchAngle) > 0 ? Number(d.maxPitchAngle) : 20;
        const minP = Number(d.minPitchAngle) < 0 ? Number(d.minPitchAngle) : -15;
        let P = S.op;
        if (!P) {
            const u = clamp(typeof before.pitch === 'number' ? before.pitch : (Number(c.pitch) || 0), -1, 1);
            const trim = clamp(PM.eLag - q / Kq, -1, 1);
            S.op = P = { eLP: u, hp2: 0, eT: trim, thI: clamp(th + q * CFG.OP_ARREST_S, minP, maxP), thT: th, e: u, lastT: now, t0: now, q0: q };
            log('own pitch control: stick', u.toFixed(3) + ', pitch', th.toFixed(1) + '°, pitch rate', q.toFixed(1) + '°/s, V/S',
                Math.round(vs) + ', trim estimate', trim.toFixed(3) + ', Kq', Math.round(kq220()));
            setElev(c, cmd, u);
            return;
        }
        const dt = clamp((now - P.lastT) / 1000, 0, 0.1);
        P.lastT = now;
        if (dt <= 0) { setElev(c, cmd, P.e); return; }
        const age = (now - P.t0) / 1000;

        // outer loop: V/S -> pitch target (geometric gain from the true airspeed) + learnt pitch for that V/S
        const vsT = S.vsCmd !== null && S.vsCmd !== undefined ? S.vsCmd : (Number(A.targetVerticalSpeed) || 0);
        const kv = CFG.OP_VS_GAIN * 57.3 / (tas * 101.3);
        const err = vsT - vs;
        const raw = P.thI + kv * err;
        if (!((raw >= maxP && err > 0) || (raw <= minP && err < 0))) P.thI = clamp(P.thI + kv * CFG.OP_VS_I * err * dt, minP, maxP);
        const thWant = clamp(P.thI + kv * err, minP, maxP);
        P.thT += clamp(thWant - P.thT, -CFG.OP_PITCH_RATE * dt, CFG.OP_PITCH_RATE * dt);

        // middle loop: pitch error -> pitch rate; your own pitch rate at engage fades out over OP_ARREST_S
        let qCmd = clamp((P.thT - th) / CFG.OP_T_PITCH, -CFG.OP_Q_MAX, CFG.OP_Q_MAX);
        const wq = Math.exp(-age / CFG.OP_ARREST_S);
        qCmd = wq * P.q0 + (1 - wq) * qCmd;

        // inner loop: pitch rate -> elevator through the response model, trim learnt by the integral
        const qe = qCmd - q;
        let e = P.eT + (qCmd + CFG.OP_KPQ * qe) / Kq;
        P.eT = clamp(P.eT + CFG.OP_KIQ * qe / Kq * dt, -1, 1);
        e = clamp(e, -1, 1);
        P.e += clamp(e - P.e, -CFG.OP_RATE * dt, CFG.OP_RATE * dt);

        // oscillation guard: if the elevator keeps see-sawing, the aircraft answers stronger than the model says
        // -> lower the gains until it is calm (kept for this aircraft for the rest of the session)
        P.eLP += (P.e - P.eLP) * Math.min(1, dt / 1.5);
        const hp = P.e - P.eLP;
        P.hp2 += (hp * hp - P.hp2) * Math.min(1, dt / 2);
        if (age > CFG.OP_GUARD_AFTER_S) {
            const rms = Math.sqrt(P.hp2);
            if (rms > CFG.OP_GUARD_ON) {
                const m0 = PM.mult;
                PM.mult = Math.min(CFG.OP_GUARD_MAX, PM.mult * (1 + CFG.OP_GUARD_RATE * dt));
                if (!P.guardLogged && PM.mult > 1.2 && m0 <= 1.2) { P.guardLogged = true; log('pitch: elevator see-saw detected, gains lowered'); }
            } else if (rms < CFG.OP_GUARD_OFF) PM.mult = Math.max(1, PM.mult * (1 - 0.01 * dt));
        }
        setElev(c, cmd, P.e);
    }

    // ---- sensitivity: GeoFS's PID gains per aircraft x SENS (originals kept), with an automatic back-off when it see-saws
    const PID_BASE = {};
    const SENS_LIVE = {};    // per aircraft: { p, r } current multipliers (lowered by the guard if needed)
    S.pidBase = PID_BASE; S.sensLive = SENS_LIVE;
    function perAircraft(map, name, dflt) {
        let v = dflt; const n = name.toLowerCase();
        for (const k in (map || {})) if (n.includes(k.toLowerCase())) v = map[k];
        return v;
    }
    function applySensitivity(A) {
        const P = A.PIDs; if (!P) return;
        const name = acName() || '?';
        if (!PID_BASE[name]) {
            PID_BASE[name] = {};
            ['pitchAngle', 'elevatorPitch', 'bankAngle', 'aileronsRoll'].forEach(k => {
                if (P[k] && isFinite(P[k]._kp)) PID_BASE[name][k] = { kp: P[k]._kp, ki: P[k]._ki };
            });
        }
        if (!SENS_LIVE[name]) SENS_LIVE[name] = { gp: 1, gr: 1 };
        const B = PID_BASE[name], L = SENS_LIVE[name];
        const E = perAircraft(CFG.SENS_ELEV_AIRCRAFT, name, CFG.SENS_ELEV);
        const Pv = perAircraft(CFG.SENS_PITCH_AIRCRAFT, name, CFG.SENS_PITCH);
        const sig = E + '/' + Pv;
        if (L.logged !== sig) { L.logged = sig; log('sensitivity for', name + ': elevator x' + E + ', V/S x' + Pv + ', roll x' + CFG.SENS_ROLL); }
        L.E = E; L.Pv = Pv;
        const set = (k, f) => { if (P[k] && B[k]) { P[k]._kp = B[k].kp * f; P[k]._ki = B[k].ki * f; } };
        // the guard scales every factor proportionally (gp/gr = 1 when it never fired) - per-aircraft values are never replaced
        const own = concordeMode();
        set('pitchAngle', own ? 1 : Pv * L.gp);
        set('elevatorPitch', own ? 1 : E * L.gp);
        set('bankAngle', CFG.SENS_ROLL * L.gr);
        set('aileronsRoll', CFG.SENS_AILERON * L.gr);
    }
    // anything that legitimately moves the controls: target changes, engage, flaps, gear
    function maneuverCheck() {
        const A = ap(), c = window.controls || {};
        let fl = '', gr = '';
        try { const f = c.flaps; fl = f && typeof f === 'object' ? [f.target, f.positionTarget, f.position].join(',') : String(f); } catch (e) {}
        try { const g = c.gear; gr = g && typeof g === 'object' ? [g.target, g.position].join(',') : String(g); } catch (e) {}
        const t = S.tgt || {};
        const sig = [A && A.on, t.altitude, t.verticalSpeed, t.speed, Math.round((t.course || 0) / 5), S.loc, S.gs, fl, gr].join('|');
        if (sig !== S.manSig) { S.manSig = sig; S.manT = performance.now(); }
    }
    // outputs never jump: elevator / ailerons follow the AP at a limited rate, starting from your stick at engage
    function smoothOutputs(c, before, cmd) {
        const now = performance.now();
        if (!S.sm) {
            S.sm = { t: now, ax: {} };
            ['pitch', 'roll'].forEach(k => { S.sm.ax[k] = { v: typeof before[k] === 'number' ? before[k] : (Number(c[k]) || 0), lp: null, hp2: 0 }; });
        }
        const dt = clamp((now - S.sm.t) / 1000, 0, 0.1);
        S.sm.t = now;
        const name = acName() || '?', L = SENS_LIVE[name];
        [['pitch', CFG.SMOOTH_PITCH_RATE, 'p'], ['roll', CFG.SMOOTH_ROLL_RATE, 'r']].forEach(([k, rate, axis]) => {
            if (k === 'pitch' && concordeMode()) return;            // own pitch control has its own smoothing and guard
            let want = cmd[k];
            if (k === 'pitch' && typeof want !== 'number' && typeof cmd.rawPitch === 'number') want = cmd.rawPitch;
            if (typeof want !== 'number') return;
            const a = S.sm.ax[k];
            a.v = rate > 0 ? a.v + clamp(want - a.v, -rate * dt, rate * dt) : want;
            cmd[k] = a.v; c[k] = a.v;
            if (k === 'pitch' && typeof cmd.rawPitch === 'number') { cmd.rawPitch = a.v; c.rawPitch = a.v; }
            if (CFG.GUARD && L) guardAxis(L, axis, a, now);
        });
    }

    // ---- AP sync indicator ------------------------------------------------------------------------------
    function leverAvg(c) {
        const ks = ['throttle1', 'throttle2', 'throttle3', 'throttle4'].filter(k => typeof c[k] === 'number');
        if (ks.length) return ks.reduce((a, k) => a + c[k], 0) / ks.length;
        const lr = ['throttleLeft', 'throttleRight'].filter(k => typeof c[k] === 'number');
        if (lr.length) return lr.reduce((a, k) => a + c[k], 0) / lr.length;
        return Number(c.throttle) || 0;
    }
    // The user's real stick / throttle from the gamepad, processed exactly like GeoFS does (controls.updateJoystick +
    // controls.update). GeoFS skips all axis setters while the AP is on, so controls.* cannot be used for this.
    // Verified live (27 Nov 2026): AP off = identical to controls.* ; AP on = follows the hardware.
    // pitch in rawPitch units (no trim), throttle in controls units (negative = reverse), null if not bound.
    function readUserInput(opts) {
        opts = opts || {};
        const J = window.controls && controls.joystick, P = geofs.preferences && geofs.preferences.joystick;
        if (!J || !J.axes || !P || !P.axis || controls.mode !== 'joystick') return null;
        const pads = Array.from(navigator.getGamepads ? navigator.getGamepads() : []).slice(0, 5).filter(Boolean);
        const SET = controls.axisSetters || {};
        const read = gid => {
            const a = J.axes[gid]; if (!a) return null;
            const pad = (opts.snapshot && J.sticks && J.sticks[a.stick]) || pads[a.stick] || (J.sticks && J.sticks[a.stick]);
            if (!pad || !pad.axes) return null;
            let v = pad.axes[a.id]; if (typeof v !== 'number' || isNaN(v)) return null;
            const st = SET[P.axis[gid]] || {};
            v = Math.max(st.min || -1, Math.min(st.max || 1, v));
            const cal = (P.calibration && P.calibration[gid]) || { center: 0, multiplier: 1 };
            v = (v - (cal.center || 0)) * (cal.multiplier === undefined ? 1 : cal.multiplier);
            if (P.multiplier && P.multiplier[gid]) v = -v;
            return v;
        };
        const last = {};
        for (const gid in J.axes) {
            const fn = P.axis[gid];
            if (fn && fn !== 'none') { const v = read(gid); if (v !== null) last[fn] = v; }
        }
        let pitch = null;
        if (last.pitch !== undefined) {
            let r = last.pitch * (P.sensitivity || 1) * ((controls.multiplier && controls.multiplier.pitch) || 1);
            const ex = controls.keyboard && controls.keyboard.override ? controls.keyboard.exponential : controls.exponential;
            r = r * Math.pow(Math.abs(r), Number(ex) || 0);
            r = clamp(r, -1, 1);
            pitch = opts.noTrim ? r : r + (controls.elevatorTrim || 0);
        }
        const lev = k => last[k] !== undefined ? (last[k] + 1) / 2 : null;
        const all = lev('throttle'), Lt = lev('throttleLeft'), Rt = lev('throttleRight');
        const levers = [];
        const left = Lt !== null ? Lt : all, right = Rt !== null ? Rt : all;
        if (left !== null) levers.push(left);
        if (right !== null && (Lt !== null || Rt !== null)) levers.push(right);
        for (let i = 1; i <= 4; i++) { const v = lev('throttle' + i); if (v !== null) levers.push(v); }
        let hasRev = false;
        try { hasRev = !!geofs.aircraft.instance.definition.reverse; } catch (e) {}
        const lr = controls.lowerThrottleReverse || 0;
        const toCtl = t => {
            let rev = 0;
            if (hasRev && lr > 0 && !opts.noReverse) {
                const r = 0.01 * lr;
                if (t > r) t = (t - r) / (1 - r); else { rev = (r - t) / r; t = 0; }
            }
            return clamp(t - rev, hasRev ? -1 : 0, 1);
        };
        const out = levers.map(toCtl);
        const throttle = out.length ? out.reduce((a, b) => a + b, 0) / out.length : null;
        if (pitch === null && throttle === null) return null;
        return { pitch, throttle, levers: out };
    }
    function captureUserInput(c) {
        const p = Number(c.pitch) || 0, t = leverAvg(c), A = ap(), ap_ = S.applied;
        const u = S.userIn || { pitch: p, thr: t };
        // restore() can run several times per frame (nested GeoFS control updates): values that are exactly what we
        // wrote ourselves are the AP's, not yours, so they are ignored
        const ownP = A && A.on && ap_ && Math.abs(p - ap_.pitch) < 1e-9;
        const ownT = A && A.on && ap_ && Math.abs(t - ap_.thr) < 1e-9;
        S.userIn = { pitch: ownP ? u.pitch : p, thr: ownT ? u.thr : t, t: performance.now() };
    }
    var SYNC = null;   // var: the tick can run before this line (no 'before initialization' error)
    function buildSync() {
        const css = document.createElement('style');
        css.textContent = `
        #applus-sync { position: fixed; z-index: 10000; display: none; gap: 34px; pointer-events: none; font-family: Arial, sans-serif; }
        #applus-sync .sb { position: relative; width: 26px; display: flex; flex-direction: column; align-items: center; }
        #applus-sync .bar { position: relative; width: 26px; height: 128px; box-sizing: border-box; border: 2px solid rgba(255,255,255,.85);
            border-radius: 9px; background: rgba(0,0,0,.5); overflow: visible; }
        #applus-sync .bar.ok { background: rgba(28,112,60,.7); border-color: #fff; }
        #applus-sync .fill { position: absolute; left: 0; right: 0; background: rgba(255,90,100,.62); border-radius: 2px; opacity: .7; }
        #applus-sync .ap { position: absolute; left: -7px; right: -7px; height: 4px; margin-top: -2px; background: rgba(255,255,255,.7); border-radius: 2px;
            box-shadow: 0 0 2px rgba(0,0,0,.6); }
        #applus-sync .ar { position: absolute; width: 0; height: 0; margin-top: -9px; border-top: 9px solid transparent; border-bottom: 9px solid transparent;
            filter: drop-shadow(0 0 4px rgba(255,40,40,.95)); }
        #applus-sync .ar.l { left: -20px; border-left: 14px solid #ff3b30; }
        #applus-sync .ar.r { right: -20px; border-right: 14px solid #ff3b30; }
        #applus-sync .bar.ok .fill, #applus-sync .bar.ok .ar { display: none; }
        #applus-sync .lb { margin-top: 6px; font: bold 11px/12px Arial, sans-serif; letter-spacing: .8px; color: #d8dde3; text-shadow: 0 0 3px #000; }`;
        document.head.appendChild(css);
        const root = document.createElement('div');
        root.id = 'applus-sync';
        const mk = name => {
            const sb = document.createElement('div'); sb.className = 'sb';
            sb.innerHTML = '<div class="bar"><div class="fill"></div><div class="ar l"></div><div class="ar r"></div><div class="ap"></div></div><div class="lb">' + name + '</div>';
            root.appendChild(sb);
            return { bar: sb.querySelector('.bar'), fill: sb.querySelector('.fill'), ap: sb.querySelector('.ap'), l: sb.querySelector('.ar.l'), r: sb.querySelector('.ar.r') };
        };
        const elev = mk('ELEV'), thr = mk('THR');
        (document.body || document.documentElement).appendChild(root);
        SYNC = { root, elev, thr, anchor: null, anchorT: 0 };
    }
    // GeoFS's state indicators (BRAKES / GEAR / FLAPS pads: div.geofs-textOverlay.control-pad-dyn-label.geofs-visible)
    // and the radio button next to them: the sync bars go in the gap between the two
    function visRect(e) {
        if (!e || !e.getBoundingClientRect) return null;
        const r = e.getBoundingClientRect();
        if (!r.width || !r.height) return null;
        const cs = getComputedStyle(e);
        if (cs.display === 'none' || cs.visibility === 'hidden' || Number(cs.opacity) === 0) return null;
        return r;
    }
    function uiVisible(el) {
        if (!el || !el.getBoundingClientRect) return false;
        const r = el.getBoundingClientRect();
        if (!r.width || !r.height || r.bottom < 0 || r.top > window.innerHeight || r.right < 0 || r.left > window.innerWidth) return false;
        for (let e = el; e && e !== document.body && e.nodeType === 1; e = e.parentElement) {
            const cs = getComputedStyle(e);
            if (cs.display === 'none' || cs.visibility === 'hidden' || Number(cs.opacity) < 0.05) return false;
        }
        return true;
    }
    function findSyncAnchor() {
        const vw = window.innerWidth, vh = window.innerHeight;
        const pads = [];
        document.querySelectorAll('.control-pad-dyn-label.geofs-visible').forEach(e => {
            const r = visRect(e);
            if (r && r.width < 260 && r.height < 160 && r.bottom > 0 && r.top < vh && r.right > 0 && r.left < vw) pads.push(r);
        });
        if (!pads.length) return null;
        // the column/row the indicators live in, plus every other GeoFS pad in it (OPTION, ACCES, ...)
        let L = Math.min(...pads.map(r => r.left)), R = Math.max(...pads.map(r => r.right));
        let T = Math.min(...pads.map(r => r.top)), B = Math.max(...pads.map(r => r.bottom));
        const cx = (L + R) / 2;
        document.querySelectorAll('[class*="control-pad"]').forEach(e => {
            const r = visRect(e); if (!r || r.width > 260 || r.height > 160) return;
            const mid = (r.left + r.right) / 2;
            if (Math.abs(mid - cx) < Math.max(40, (R - L) / 2) && r.bottom <= T + 2 && r.top > vh * 0.25) {   // same column, above
                if (!/radio/i.test(String(e.className) + ' ' + (e.textContent || ''))) T = Math.min(T, r.top);
            }
        });
        let radio = null;
        document.querySelectorAll('[class*="radio" i], [title*="radio" i], [data-tooltip*="radio" i], button, [class*="control-pad"]').forEach(e => {
            const txt = (String(e.className) + ' ' + (e.title || '') + ' ' + (e.getAttribute && (e.getAttribute('data-tooltip') || '')) + ' ' +
                         (e.children.length < 8 ? (e.textContent || '').replace(/\s+/g, '') : '')).toLowerCase();
            if (!/radio/.test(txt)) return;
            const r = visRect(e); if (!r || r.width > 300 || r.height > 300) return;
            if (r.bottom <= T && (!radio || r.bottom > radio.bottom)) radio = r;           // the one directly above the column
        });
        const vertical = (B - T) > (R - L) * 1.5;
        return { L, R, T, B, cx, radio, vertical };
    }
    function syncIndicator() {
        if (!S.ready || !CFG.SYNC_INDICATOR || typeof document.createElement !== 'function' || !document.body) return;   // not before the whole script has loaded
        const A = ap();
        if (!SYNC) buildSync();
        // hidden together with the GeoFS UI (H key): only shown while the autopilot panel itself is visible
        const show = !!(A && A.on && S.apCmd) && uiVisible(document.querySelector('.geofs-autopilot-bar'));
        SYNC.root.style.display = show ? 'flex' : 'none';
        if (!show) return;
        const now = performance.now();
        if (!SYNC.anchor || now - SYNC.anchorT > 1000) {
            SYNC.anchor = findSyncAnchor(); SYNC.anchorT = now;
            if (SYNC.anchor && !SYNC.logged) { SYNC.logged = true; log('sync indicator: indicators found' + (SYNC.anchor.radio ? ', radio button found' : ', no radio button found (placed above the indicators)')); }
        }
        const a = SYNC.anchor;
        const sc = CFG.SYNC_SCALE || 1;
        SYNC.root.style.transformOrigin = 'top left'; SYNC.root.style.transform = 'scale(' + sc + ')';
        const w = (SYNC.root.offsetWidth || 86) * sc, h = (SYNC.root.offsetHeight || 146) * sc, pad = 22 * sc;   // pad: arrows stick out
        if (a) {
            // in the column of GeoFS pads: centred between the RADIO button and the top pad (OPTION ...)
            const left = a.cx - w / 2;
            const gapTop = a.radio ? a.radio.bottom : Math.max(4, a.T - h - 40);
            const top = gapTop + Math.max(0, (a.T - gapTop - h) / 2);
            SYNC.root.style.left = Math.round(clamp(left, pad, window.innerWidth - w - pad)) + 'px';
            SYNC.root.style.top = Math.round(clamp(top, 4, window.innerHeight - h - 4)) + 'px';
        } else { SYNC.root.style.left = '20px'; SYNC.root.style.top = Math.round(window.innerHeight - h - 70) + 'px'; }
        S.syncDebug = { anchor: a, left: SYNC.root.style.left, top: SYNC.root.style.top, w, h };
        // elevator compared without trim on both sides: the AP writes rawPitch, your stick also sets rawPitch
        const apE = typeof S.apCmd.rawPitch === 'number' ? S.apCmd.rawPitch : (typeof S.apCmd.pitch === 'number' ? S.apCmd.pitch : null);
        const apT = typeof S.apThr === 'number' ? S.apThr : (typeof S.apCmd.throttle === 'number' ? S.apCmd.throttle : null);
        // fraction from the bottom (0) to the top (1)
        const fe = x => clamp(CFG.SYNC_ELEV_UP_IS_PULL ? (x + 1) / 2 : (1 - x) / 2, 0, 1);
        const ft = x => clamp(x, 0, 1);
        const draw = (B, ap, user, frac, margin) => {
            if (ap === null) { B.bar.parentElement.style.display = 'none'; return; }
            B.bar.parentElement.style.display = '';
            const a = frac(ap), u = frac(user);
            const ok = Math.abs(ap - user) <= margin;
            B.bar.classList.toggle('ok', ok);
            B.ap.style.top = ((1 - a) * 100) + '%';
            const lo = Math.min(a, u), hi = Math.max(a, u);
            B.fill.style.top = ((1 - hi) * 100) + '%'; B.fill.style.height = ((hi - lo) * 100) + '%';
            B.l.style.top = B.r.style.top = ((1 - u) * 100) + '%';
        };
        let ui = null;
        try { ui = readUserInput({ snapshot: true, noTrim: true }); } catch (e) {}
        const fb = S.userIn || {};
        const uP = ui && ui.pitch !== null ? ui.pitch : (typeof fb.pitch === 'number' ? fb.pitch : null);   // keyboard: fallback
        const uT = ui && ui.throttle !== null ? ui.throttle : (typeof fb.thr === 'number' ? fb.thr : null);
        S.syncUser = { pitch: uP, thr: uT, fromGamepad: !!ui };
        if (uP !== null) draw(SYNC.elev, apE, uP, fe, CFG.SYNC_MARGIN * 2);   // elevator range is -1..1
        else SYNC.elev.bar.parentElement.style.display = 'none';
        if (uT !== null) draw(SYNC.thr, apT, uT, ft, CFG.SYNC_MARGIN);
        else SYNC.thr.bar.parentElement.style.display = 'none';
    }

    // see-saw detector on one output (elevator 'p' or aileron 'r')
    function guardAxis(L, axis, a, now) {
        const factor = axis === 'p' ? (L.E || 1) * (L.Pv || 1) / (CFG.SENS_PITCH || 1) : CFG.SENS_ROLL;
        const amp = CFG.GUARD_AMP * Math.sqrt(Math.max(1, factor));
        if (!a.ext) { a.ext = []; a.dir = 0; a.peak = a.v; a.hi = a.v; a.lo = a.v; }
        // track turning points with hysteresis = amp
        if (a.dir === 0) {
            a.hi = Math.max(a.hi, a.v); a.lo = Math.min(a.lo, a.v);
            if (a.v - a.lo > amp) { a.dir = 1; a.peak = a.v; }
            else if (a.hi - a.v > amp) { a.dir = -1; a.peak = a.v; }
        } else if (a.dir > 0) {
            if (a.v > a.peak) a.peak = a.v;
            else if (a.v < a.peak - amp) { a.ext.push(now); a.dir = -1; a.peak = a.v; }
        } else {
            if (a.v < a.peak) a.peak = a.v;
            else if (a.v > a.peak + amp) { a.ext.push(now); a.dir = 1; a.peak = a.v; }
        }
        const win = CFG.GUARD_WINDOW_S * 1000;
        while (a.ext.length && now - a.ext[0] > win) a.ext.shift();
        const key = 'g' + axis, lastKey = 'last' + axis;
        const quiet = now - (S.manT || 0) > CFG.GUARD_QUIET_S * 1000;
        if (quiet && a.ext.length >= CFG.GUARD_EXTREMES) {
            let ok = true;
            for (let i = 1; i < a.ext.length; i++) { const half = (a.ext[i] - a.ext[i - 1]) / 1000; if (half < 0.25 || half > 5) { ok = false; break; } }
            if (ok && now - (L[lastKey] || 0) > CFG.GUARD_COOLDOWN_S * 1000 && L[key] > CFG.GUARD_FLOOR + 1e-6) {
                L[key] = Math.max(CFG.GUARD_FLOOR, L[key] * (1 - CFG.GUARD_STEP));
                L['cap' + axis] = L[key];            // it see-sawed above this level: do not climb back over it this session
                L[lastKey] = now; a.ext = [];
                log('sensitivity: ' + (axis === 'p' ? 'pitch' : 'roll') + ' see-saw, softened to ' + Math.round(L[key] * 100) + '%');
            }
        }
        const cap = L['cap' + axis] || 1;
        if (L[key] < cap && now - (L[lastKey] || 0) > CFG.GUARD_RECOVER_AFTER_S * 1000) L[key] = Math.min(cap, L[key] + 0.002);
    }

    // classic mode engage: GeoFS starts its elevator PID from 0 -> the nose drops on aircraft that fly with a lot of
    // elevator (A380 ~0.3). For the first frames the PID integral is set so that its output equals the elevator you had.
    function classicEngageMatch(A, c, before, cmd) {
        if (concordeMode() || !S.cem) return;
        if (S.cem.n >= 8) { S.cem = null; return; }
        S.cem.n++;
        const ep = A.PIDs && A.PIDs.elevatorPitch;
        const k = typeof cmd.rawPitch === 'number' ? 'rawPitch' : (typeof cmd.pitch === 'number' ? 'pitch' : null);
        if (!k || !ep || !('_integral' in ep) || typeof before[k] !== 'number') return;
        if (S.cem.u === undefined) S.cem.u = before[k];
        const u = S.cem.u;
        const out = clamp(ep._kp * (ep._setPoint - ep._previousInput) + ep._integral, -1, 1);
        let f = Math.abs(out) > 0.02 ? cmd[k] / out : (S.cem.f || 1);
        if (!isFinite(f) || f < 0.1 || f > 5) f = S.cem.f || 1;
        S.cem.f = f;
        ep._integral = clamp(ep._integral + (u - cmd[k]) / f, -1, 1);
        if (S.cem.n === 1) log('engage: elevator taken over at', u.toFixed(3) + ' (AP wanted', cmd[k].toFixed(3) + ', scale', f.toFixed(2) + ')');
        cmd[k] = u; c[k] = u;
        if (S.apVals) S.apVals[k] = u;
        if (k === 'rawPitch') { cmd.pitch = u; c.pitch = u; }
    }

    // split throttle levers (left/right or per engine) would otherwise keep the user's lever position
    // on some engines while the AP only drives controls.throttle -> V/S depended on the levers
    const THR_KEYS = ['throttleLeft', 'throttleRight', 'throttle1', 'throttle2', 'throttle3', 'throttle4'];
    const REV_KEYS = ['reverse', 'reverseLeft', 'reverseRight', 'reverse1', 'reverse2', 'reverse3', 'reverse4'];
    function spreadThrottle(c) {
        const A = ap();
        if (!c || !CFG.OVERRIDE_THROTTLE || !A || !A.on || typeof S.apThr !== 'number') return;
        c.throttle = S.apThr;
        THR_KEYS.forEach(k => { if (typeof c[k] === 'number') c[k] = S.apThr; });
        REV_KEYS.forEach(k => { if (typeof c[k] === 'number') c[k] = 0; });
    }

    function hookControls() {
        const c = window.controls;
        if (!c || c.__applusHooked) return;
        const restore = () => {
            const A = ap();
            captureUserInput(c);     // your joystick / levers as they are, before the AP override (for the sync indicator)
            if (!CFG.JOYSTICK_OVERRIDE || !A || !A.on || !S.apCmd) return;
            for (const k in S.apCmd) c[k] = S.apCmd[k];
            // the AP writes rawPitch only on some aircraft; the elevator itself follows rawPitch
            if (typeof S.apCmd.rawPitch === 'number' && typeof S.apCmd.pitch !== 'number' && typeof c.pitch === 'number') c.pitch = S.apCmd.rawPitch;
            spreadThrottle(c);
            S.applied = { pitch: Number(c.pitch) || 0, thr: leverAvg(c) };
        };
        let any = false;
        ['update', 'updateJoystick', 'applyJoystick'].forEach(fn => {
            if (typeof c[fn] === 'function') {
                const o = c[fn];
                c[fn] = function () { const r = o.apply(this, arguments); restore(); return r; };
                any = true;
            }
        });
        if (c.joystick && typeof c.joystick.update === 'function') {
            const o = c.joystick.update;
            c.joystick.update = function () { const r = o.apply(this, arguments); restore(); return r; };
            any = true;
        }
        if (any) { c.__applusHooked = true; log('controls hooked (joystick override while AP on)'); }
    }

    // ------------------------------------------------------------ main tick (UI + slow logic)
    function tick() {
        hookAutopilot(); hookControls(); buildButtons(); bindInputs(); extendILSRange(); layoutButtons();
        const A = ap(); if (!A || !S.hooked) return;
        // AP switched off without turnOff (GeoFS or another script cleared .on): clean up the same way
        if (S.wasOn && !A.on) { S.wasOn = false; S.apOffT = performance.now(); apOffCleanup('AP went off (not via turnOff)'); }
        if (A.on) S.wasOn = true;

        restoreValues();
        writeDisplays();
        updateTrack(ownPos());

        const g = ilsGeometry();
        S.lastG = g;
        if (!g) {
            S.loc = 'off'; S.gs = 'off'; S.gsVs = null;
            setBtn('loc', 'off', '', 'Localizer: tune an ILS first');
            setBtn('gs', 'off', '', 'Glideslope: tune an ILS first');
        } else {
            const dTxt = g.d.toFixed(1) + ' NM';
            const pathTxt = g.err === null ? '' : (g.err >= 0 ? Math.round(g.err) + ' ft below path' : Math.round(-g.err) + ' ft above path');
            const locTip = `Localizer ${g.ils.nav.id || ''} · ${dTxt} · ${Math.abs(g.xtk * NM_TO_M).toFixed(0)} m ${g.xtk >= 0 ? 'left' : 'right'}`;
            const gsTip = `Glideslope · ${dTxt} · ${pathTxt}`;
            checkCaptures(g);
            if (S.loc === 'off') setBtn('loc', 'off', locCanCapture(g) ? 'AVAIL' : '', locTip);
            else setBtn('loc', S.loc, S.loc === 'armed' ? 'ARM' : 'CAP', locTip);
            if (S.gs === 'off') setBtn('gs', 'off', gsCanCapture(g) ? 'AVAIL' : '', gsTip);
            else setBtn('gs', S.gs, S.gs === 'armed' ? 'ARM' : 'CAP', gsTip);
        }

        {
            const bs = bankSel();
            setBtn('bank', 'off', bs ? bs + '°' : 'AUTO',
                (bs ? 'HDG turns at max ' + bs + '° bank' : 'AUTO: HDG turns at ~' + CFG.TURN_RATE_DEG_S + '°/s, bank chosen for the speed and altitude') +
                ' (NAV and LOC always AUTO). Click: next, right-click: previous');
        }
        setBtn('step', S.step ? 'captured' : 'off', S.step ? 'ON' : '',
            S.step ? 'Step climbs ON: a higher flight-plan ALT is flown at +' + CFG.STEP_CLIMB_VS + ' fpm (no descents)'
                   : 'Step climbs OFF: flight-plan ALT / SPD / V/S are notes only');
        if (!A.on) S.lastFrame = 0;
        try {   // remember when the selected flight-plan waypoint last changed
            const sel = fpSelectedIndex(fpWaypoints());
            const ref = sel ? sel.ref : null;
            if (ref !== S.fpSelLast) { S.fpSelSeen = S.fpSelLast !== undefined; S.fpSelLast = ref; S.fpSelT = performance.now(); }
        } catch (e) {}
        if (A.on && S.lnav) lnavStep();

        const navB = $('.geofs-autopilot-NAV'), hdgB = $('.geofs-autopilot-HDG');
        if (navB && hdgB) {
            if (navB.classList.contains('green-pad') !== S.lnav) navB.classList.toggle('green-pad', S.lnav);
            if (hdgB.classList.contains('green-pad') === S.lnav) hdgB.classList.toggle('green-pad', !S.lnav);
        }
    }

    if (typeof document.addEventListener === 'function') ['pointerdown', 'mousedown', 'click', 'touchstart'].forEach(ev => document.addEventListener(ev, e => {
        try { if (e.target && e.target.closest && e.target.closest('.geofs-autopilot-HDG')) S.userHdgT = performance.now(); } catch (x) {}
    }, true));
    setInterval(() => { try { tick(); } catch (e) { console.warn('[AP+]', e); } }, CFG.TICK_MS);
    S.ready = true;
    log('loaded v1.9.7');
})();
