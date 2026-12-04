import sys
from pathlib import Path as _Path
# The repo root is the first parent that holds the rover package.
REPO=next(p for p in _Path(__file__).resolve().parents if (p/'rover'/'__init__.py').is_file())
if str(REPO) not in sys.path:sys.path.insert(0,str(REPO))
import csv
from dataclasses import replace
import math
from pathlib import Path
import tempfile
import unittest
import numpy as np
from rover.config import load_config
from rover.model import linear_model,relative_dynamics,design,controllability,observability,cartesian_transition
from rover.sensing import Pair,Measurement,estimate,amplitude,encode_v2,parse_v2,DeviceClock
from rover.observer import Observer
from rover.controller import Tracker
from rover.hardware import validate_hardware,map_actuators
from rover.simulation import run_simulation
from rover.calibrate import fit_model,evaluate


def perfect_pair(cfg,seq=1,t=0.,rho=1.5,beta=.1,phi=0.,gap=.18):
    delta=np.deg2rad(cfg['dither_deg'])
    return Pair(seq,t,gap,phi-delta,phi+delta,amplitude(rho,beta,phi-delta,cfg),
                amplitude(rho,beta,phi+delta,cfg),.1,.1,1)


class ModelTests(unittest.TestCase):
    def setUp(self):self.cfg=load_config()

    def test_numeric_linearization(self):
        c=self.cfg;A,B,_,_=linear_model(c['nominal_speed'],c['desired_range']);x=np.array([c['desired_range'],0.,0.]);v=c['nominal_speed'];h=1e-6
        numeric=np.column_stack([(relative_dynamics(x+np.eye(3)[i]*h,v,0,v,0)-relative_dynamics(x-np.eye(3)[i]*h,v,0,v,0))/(2*h) for i in range(3)])
        np.testing.assert_allclose(A,numeric,atol=1e-8)

    def test_structure_and_stationary_degeneracy(self):
        A,B,_,C=linear_model(.18,1.2)
        self.assertEqual(np.linalg.matrix_rank(controllability(A,B)),3)
        self.assertEqual(np.linalg.matrix_rank(observability(A,C)),3)
        self.assertEqual(np.linalg.matrix_rank(observability(A*0,C)),2)

    def test_both_designs_are_stable_and_steer_left(self):
        for method in ['lqi','place']:
            d=design(self.cfg,method)
            self.assertLess(max(abs(np.linalg.eigvals(d['Ad']-d['Bd']@d['K']))),1)
            self.assertGreater((-d['K']@np.array([0,.1,0,0]))[1],0)

    def test_cartesian_exact_motion(self):
        x=np.array([2.,0.,.1,0.]);P=np.eye(4)
        y,_=cartesian_transition(x,P,1.,.2,0.,0.)
        np.testing.assert_allclose(y,[1.9,0,.1,0])
        y,_=cartesian_transition(x,P,1.,0.,np.pi/2,0.)
        np.testing.assert_allclose(y,[0,-2.1,0,-.1],atol=1e-12)


class SensingTests(unittest.TestCase):
    def setUp(self):self.cfg=load_config()

    def test_closed_form_roundtrip_nonunit_exponent_and_boresight(self):
        self.cfg.update(range_exponent=1.3,boresight_deg=4.)
        for beta in [-.3,0,.3]:
            m,why=estimate(perfect_pair(self.cfg,beta=beta),self.cfg)
            self.assertEqual(why,'accepted');np.testing.assert_allclose(m.y,[1.5,beta],atol=1e-10)
            self.assertGreater(np.linalg.eigvalsh(m.covariance).min(),0)

    def test_bad_quality_and_nonfinite_rejected(self):
        p=perfect_pair(self.cfg)
        for bad in [replace(p,flags=5),replace(p,flags=3),replace(p,flags=0),replace(p,amplitude_plus=np.nan),replace(p,gap=6.42)]:
            self.assertIsNone(estimate(bad,self.cfg)[0])

    def test_capture_order_bit_is_not_a_quality_fault(self):
        p=perfect_pair(self.cfg)
        self.assertEqual(estimate(replace(p,flags=9),self.cfg)[1],'accepted')
        for bad in [13,11,8]:self.assertIsNone(estimate(replace(p,flags=bad),self.cfg)[0])
        self.assertIsNotNone(parse_v2(encode_v2([1,100000,280000,300000,-20,20,100,100,1,1,200,200,9])))
        self.assertIsNone(parse_v2(encode_v2([1,100000,280000,300000,-20,20,100,100,1,1,200,200,16])))

    def test_clock_handles_plus_captured_first(self):
        clock=DeviceClock(.04)
        # A+ midpoint (tp) precedes A- midpoint (tm) by 0.405 s; emit 20 ms after the later one.
        p=clock.convert([0,500000,95000,520000,-50,50,100,100,1,1,200,200,9],10.)
        self.assertAlmostEqual(p.gap,.405,places=9)
        q=clock.convert([1,600000,1005000,1025000,-50,50,100,100,1,1,200,200,1],10.505)
        self.assertAlmostEqual(q.gap,.405,places=9);self.assertAlmostEqual(q.time-p.time,.505,places=6)

    def test_crc_corruption_and_nan(self):
        line=encode_v2([1,100000,280000,300000,-20,20,100,100,1,1,200,200,1])
        self.assertIsNotNone(parse_v2(line))
        self.assertIsNone(parse_v2(line.replace('100.','101.')) if '100.' in line else parse_v2(line[:-1]+'Z'))
        self.assertIsNone(parse_v2(encode_v2([1,1,2,3,-20,20,'nan',100,1,1,200,200,1])))

    def test_clock_wrap_duplicate_and_extra_buffer_delay(self):
        clock=DeviceClock(.04)
        a=[0xfffffffe,0xffffff00-180000,0xffffff00,0xffffff80,-20,20,100,100,1,1,200,200,1]
        p=clock.convert(a,10.)
        b=[0xffffffff,100000,280000,300000,-20,20,100,100,1,1,200,200,1]
        q=clock.convert(b,10.6)
        self.assertGreater(q.time,p.time)
        self.assertGreater(10.6-q.time,.3)
        with self.assertRaises(ValueError):clock.convert(b,11.)


class ObserverTests(unittest.TestCase):
    def setUp(self):self.cfg=load_config()

    def test_delayed_update_matches_in_order_replay(self):
        initial=Measurement(0,0.,np.array([2.,.1]),np.diag([.05**2,.03**2]))
        obs1=Observer(self.cfg);obs2=Observer(self.cfg)
        obs1.initialize(initial);obs2.initialize(initial)
        m=Measurement(1,.225,np.array([1.97,.08]),np.diag([.05**2,.03**2]))
        for t in [.05,.1,.15,.2]:obs1.predict(t,.2,.04);obs2.predict(t,.2,.04)
        obs1.predict(.225,.2,.04);self.assertTrue(obs1.correct(m)[0])
        for t in [.25,.3,.35,.4]:obs1.predict(t,.2,.04);obs2.predict(t,.2,.04)
        self.assertTrue(obs2.correct(m)[0])
        np.testing.assert_allclose(obs1.state,obs2.state,atol=1e-10)
        np.testing.assert_allclose(obs1.covariance,obs2.covariance,atol=1e-10)

    def test_gate_does_not_refresh_measurement_time(self):
        o=Observer(self.cfg);o.initialize(Measurement(0,0.,np.array([1.5,0.]),np.eye(2)*.001));o.predict(.4,0,0)
        ok,why=o.correct(Measurement(1,.3,np.array([3.,1.]),np.eye(2)*.001))
        self.assertFalse(ok);self.assertEqual(why,'innovation_gate');self.assertEqual(o.last_measurement,0.)
        self.assertGreater(np.linalg.eigvalsh(o.covariance).min(),0)

    def test_reordered_update_rejected(self):
        o=Observer(self.cfg);m=Measurement(0,0.,np.array([1.5,0.]),np.eye(2)*.01);o.initialize(m);o.predict(.5,0,0)
        self.assertFalse(o.correct(m)[0])


class SafetyTests(unittest.TestCase):
    def setUp(self):self.cfg=load_config()

    def test_default_cannot_drive(self):
        with self.assertRaises(ValueError):validate_hardware(self.cfg)

    def test_no_signal_no_motion(self):
        tr=Tracker(self.cfg)
        for t in np.arange(0,3,.05):self.assertEqual(tr.command(float(t)),(0.,0.))

    def test_duplicates_do_not_acquire(self):
        tr=Tracker(self.cfg);p=perfect_pair(self.cfg,t=0)
        tr.ingest(p,.1)
        for _ in range(10):self.assertFalse(tr.ingest(p,.2)[0])
        self.assertEqual(tr.command(.2),(0.,0.))

    def test_watchdog_stops_after_previously_valid_data(self):
        tr=Tracker(self.cfg)
        for i,t in enumerate([.1,.5,.9]):tr.ingest(perfect_pair(self.cfg,seq=i,t=t-.1),t);tr.command(t)
        self.assertGreater(tr.command(1.)[0],0.)
        self.assertEqual(tr.command(2.5),(0.,0.));self.assertEqual(tr.mode,'HOLD')

    def test_stale_valid_packet_does_not_acquire(self):
        tr=Tracker(self.cfg)
        ok,why=tr.ingest(perfect_pair(self.cfg,t=0),1.)
        self.assertFalse(ok);self.assertEqual(why,'stale_measurement');self.assertEqual(tr.command(1.),(0.,0.))

    def test_rejected_packet_neither_confirms_nor_erases_consistent_observations(self):
        tr=Tracker(self.cfg)
        tr.ingest(perfect_pair(self.cfg,seq=0,t=0),.1)
        tr.ingest(replace(perfect_pair(self.cfg,seq=1,t=.4),flags=5),.5)
        self.assertEqual(tr.command(.5),(0.,0.));self.assertEqual(tr.consecutive,1)
        tr.ingest(perfect_pair(self.cfg,seq=2,t=.8),.9)
        self.assertEqual(tr.command(.9),(0.,0.))
        tr.ingest(perfect_pair(self.cfg,seq=3,t=1.2),1.3)
        self.assertGreater(tr.command(1.3)[0],0.)

    def test_motor_worker_stops_on_missing_heartbeat(self):
        import queue,sys,threading,time,types
        from unittest.mock import patch
        from rover.hardware import motor_worker
        calls=[];library={'forward_B':1}
        class Back:
            def __init__(self,**_):self.speed=0;self.forward_A=0;self.forward_B=library['forward_B']
            def forward(self):calls.append('forward')
            def stop(self):calls.append('stop')
        class Front:
            def __init__(self,**_):self.turning_offset=7
            def turn(self,angle):pass
        fake=types.SimpleNamespace(setup=lambda:None,front_wheels=types.SimpleNamespace(Front_Wheels=Front),back_wheels=types.SimpleNamespace(Back_Wheels=Back))
        with tempfile.TemporaryDirectory() as d:
            db=Path(d)/'config';db.write_text(PiCarHardwareTests.GOOD,encoding='utf-8')
            cfg=dict(self.cfg,hardware={'speed_table':[[.06,20],[.2,40],[.35,60]],'steering_table':[[-25,65],[0,90],[25,115]],
                                        'picar_database':str(db.resolve())})
            commands,status=queue.Queue(),queue.Queue()
            with patch.dict(sys.modules,{'picar':fake}):
                thread=threading.Thread(target=motor_worker,args=(commands,status,cfg));thread.start()
                self.assertEqual(status.get(timeout=1)[0],'ready')
                commands.put((time.monotonic(),.2,0));time.sleep(.03)
                self.assertIn('forward',calls)
                time.sleep(.15);self.assertEqual(calls[-1],'stop')
                commands.put(None);thread.join(timeout=1);self.assertFalse(thread.is_alive())
                # library reads a different direction than the file says (e.g. filedb last-line bug): refuse
                library['forward_B']=0;status=queue.Queue()
                thread=threading.Thread(target=motor_worker,args=(queue.Queue(),status,cfg));thread.start()
                kind,detail=status.get(timeout=1);thread.join(timeout=1)
                self.assertEqual(kind,'error');self.assertIn('forward_B',detail)

    def test_uncertain_clearance_stops_without_permanent_latch(self):
        tr=Tracker(self.cfg)
        tr.observer.initialize(Measurement(0,0.,np.array([1.,0.]),np.diag([.2**2,.02**2])))
        tr.last_accepted=0.;tr.consecutive=3
        self.assertEqual(tr.command(0.),(0.,0.))
        self.assertEqual(tr.reason,'clearance_uncertain');self.assertFalse(tr.stop_latched)

    def test_explicit_stationary_mission_uses_range_approach_and_latches(self):
        cfg=dict(self.cfg,mission='approach')
        tr=Tracker(cfg)
        for i,t in enumerate([.1,.5,.9]):tr.ingest(perfect_pair(cfg,seq=i,t=t-.1,rho=cfg['desired_range']+.05,beta=0),t)
        self.assertEqual(tr.command(.9),(0.,0.))
        self.assertTrue(tr.stop_latched);self.assertEqual(tr.reason,'stationary_target_standoff')

    def test_steering_and_speed_constraints(self):
        c=dict(self.cfg,duration=12.)
        _,rows=run_simulation(c,'nominal',2)
        for r in rows:
            self.assertLessEqual(r[7],c['max_speed']);self.assertGreaterEqual(r[7],0)
            self.assertLessEqual(abs(r[8]),np.deg2rad(c['max_steer_deg'])+1e-10)
            if r[7]==0:self.assertEqual(r[8],0.)

    def test_existing_logs_produce_no_motion(self):
        from rover.live import replay
        with tempfile.TemporaryDirectory() as tmp:
            summary=replay('Data/raw/2026-10-22_E0_baseline/E0_static_20261022_134646.csv',self.cfg,Path(tmp))
        self.assertEqual(summary['accepted'],0);self.assertEqual(summary['nonzero_commands'],0)


class CalibrationTests(unittest.TestCase):
    def test_identifiable_synthetic_fit_and_holdout(self):
        cfg=load_config();true=dict(cfg,sigma_deg=48,amplitude_constant=125,range_exponent=1.15,boresight_deg=3.)
        rows=[]
        for rho in [.8,1.2,2.]:
            for beta in [-45,-30,-15,0,15,30,45]:
                for i in range(3):
                    pair=perfect_pair(true,rho=rho,beta=np.deg2rad(beta))
                    rows.append({'flags':'1','phi_c':'0','dlt':'20','rho_true':str(rho),'beta_true':str(beta),
                                 'A_m':str(pair.amplitude_minus),'A_p':str(pair.amplitude_plus),'Aref_m':'.1','Aref_p':'.1',
                                 'seq':str(i),'dt_pair_ms':'180','t_ms':str(i*400),'_file':f'{rho}_{beta}'})
        fitted,info=fit_model(rows,cfg)
        for key in ['sigma_deg','amplitude_constant','range_exponent','boresight_deg']:
            self.assertAlmostEqual(fitted[key],true[key],places=3)
        self.assertTrue(evaluate([r for r in rows if abs(float(r['beta_true']))<=30],fitted)['passed'])
        self.assertFalse(fitted['hardware_ready'])

    def test_inadequate_data_cannot_fit(self):
        with self.assertRaises(ValueError):fit_model([],load_config())

    def test_order_bit_rows_are_used_by_fit(self):
        cfg=load_config();true=dict(cfg,sigma_deg=48,amplitude_constant=125,range_exponent=1.,boresight_deg=0.)
        rows=[]
        for rho in [.8,1.2,2.]:
            for beta in [-45,-30,-15,0,15,30,45]:
                for i in range(3):
                    pair=perfect_pair(true,rho=rho,beta=np.deg2rad(beta))
                    rows.append({'flags':'9' if i%2 else '1','phi_c':'0','dlt':'20','rho_true':str(rho),'beta_true':str(beta),
                                 'A_m':str(pair.amplitude_minus),'A_p':str(pair.amplitude_plus)})
        _,info=fit_model(rows,cfg)
        self.assertEqual(info['valid_amplitudes'],2*len(rows))

    def test_ground_truth_corrections(self):
        from rover.calibrate import read_rows
        with tempfile.TemporaryDirectory() as tmp:
            data=Path(tmp)/'S_45.csv';skip=Path(tmp)/'ambiguous.csv'
            for path in [data,skip]:
                path.write_text('seq,beta_true,rho_true,label\n0,-45.0,0.87,S_right45\n',encoding='utf-8')
            fixes={'S_45.csv':[{'field':'beta_true','logged':'-45','corrected':'45','action':'override'},
                               {'field':'label','logged':'S_right45','corrected':'S_left45','action':'override'}],
                   'ambiguous.csv':[{'field':'rho_true','logged':'1','corrected':'','action':'exclude'}]}
            rows=read_rows([data,skip],fixes)
            self.assertEqual(len(rows),1);self.assertEqual(rows[0]['beta_true'],'45');self.assertEqual(rows[0]['label'],'S_left45')
            with self.assertRaises(ValueError):
                read_rows([data],{'S_45.csv':[{'field':'beta_true','logged':'30','corrected':'45','action':'override'}]})


class MeasuredConfigTests(unittest.TestCase):
    def setUp(self):self.cfg=load_config(REPO/'Config/measured_sensor.json')

    def test_keeps_teammate_sensor_values_and_stays_disabled(self):
        c=self.cfg
        self.assertEqual((c['sigma_deg'],c['dither_deg'],c['amplitude_constant'],c['horn_limit_deg']),(77.,50.,84.,80.))
        self.assertFalse(c['hardware_ready'])
        with self.assertRaises(ValueError):validate_hardware(c)

    def test_horn_commands_respect_asymmetric_span(self):
        tr=Tracker(self.cfg)
        for t in np.arange(0,20,.25):
            phi=tr.horn_command(float(t))
            self.assertLessEqual(phi+self.cfg['dither_deg'],self.cfg['horn_limit_left_deg']+1e-9)
            self.assertGreaterEqual(phi-self.cfg['dither_deg'],-self.cfg['horn_limit_deg']-1e-9)

    def test_simulated_order_alternates(self):
        import rover.simulation as sim
        seen=[]
        original=Tracker.ingest
        def spy(self,packet,now):
            seen.append(packet.flags);return original(self,packet,now)
        from unittest.mock import patch
        with patch.object(Tracker,'ingest',spy):sim.run_simulation(dict(self.cfg,duration=6.),'nominal',1,False)
        self.assertIn(1,seen);self.assertIn(9,seen)


class TrialEvaluationTests(unittest.TestCase):
    def test_no_initial_step_has_no_overshoot_claim(self):
        from rover.simulation import summarize
        cfg=load_config()
        rows=[[t,cfg['desired_range'],0.,cfg['desired_range'],0.,0.,0.,0.,0.,0.,0.,cfg['desired_range'],0.,'TRACK','tracking',0.] for t in np.arange(0,15,.1)]
        m=summarize(rows,cfg)
        self.assertIsNone(m['overshoot_pct']);self.assertFalse(m['original_O3_pass'])

    def test_independent_reference_alignment(self):
        from rover.evaluate_trial import evaluate
        cfg=load_config();commands=[];truth=[]
        for t in np.arange(0,15.01,.1):
            truth.append({'time_s':t,'follower_x_m':.18*t,'follower_y_m':0,'follower_heading_rad':0,
                          'target_x_m':.18*t+cfg['desired_range'],'target_y_m':0})
            commands.append({'elapsed_s':t+.3,'estimated_range_m':cfg['desired_range'],'estimated_bearing_rad':0,
                             'speed_mps':.18,'steering_rad':0,'mode':'TRACK','reason':'tracking'})
        summary,_=evaluate(commands,truth,cfg,.3)
        self.assertLess(summary['range_estimation_rmse_m'],1e-10)
        self.assertEqual(summary['bearing_estimation_rmse_deg'],0.)
        self.assertTrue(summary['initial_transient_covered'])


class MultiToneTests(unittest.TestCase):
    """Frequency-diversity sensor (Phase B step 3): B2 per-tone line, power combination, kappa."""
    ROOT=REPO

    def setUp(self):self.cfg=load_config(self.ROOT/'Config/measured_multitone.json')

    def test_bins_roundtrip_crc_and_shape(self):
        from rover.sensing import encode_bins,parse_bins
        line=encode_bins(7,[10.,20.,30.],[1.,2.,3.],.5,.25)
        seq,m,p,nm,np_=parse_bins(line)
        self.assertEqual(seq,7);np.testing.assert_allclose(m,[10,20,30]);np.testing.assert_allclose(p,[1,2,3])
        self.assertEqual((nm,np_),(.5,.25))
        self.assertIsNone(parse_bins(line[:-1]+('0' if line[-1]!='0' else '1')))
        payload=line.split('*')[0].replace('B2,7,3','B2,7,4')
        import binascii
        self.assertIsNone(parse_bins(f"{payload}*{binascii.crc_hqx(payload.encode(),0xffff):04X}"))
        self.assertIsNone(parse_bins(encode_bins(1,[-1.,2.],[1.,2.],.1,.1)))
        self.assertIsNone(parse_bins(encode_v2([1,100000,280000,300000,-20,20,100,100,1,1,200,200,1])))

    def test_power_combination_noise_subtraction_and_weights(self):
        from rover.sensing import combine_bins
        a=np.array([3.,4.,0.]);self.assertAlmostEqual(combine_bins(a,0.),np.sqrt(25/3))
        self.assertAlmostEqual(combine_bins(a,1.),np.sqrt(25/3-1))
        self.assertEqual(combine_bins([.5,.5],1.),0.)          # noise-only clamps at zero
        self.assertAlmostEqual(combine_bins(a,0.,[0,1,0]),4.)  # single-tone selection
        for bad in ([1,1],[-1,1,1],[0,0,0]):
            with self.assertRaises(ValueError):combine_bins(a,0.,bad)

    def test_power_average_over_tones_suppresses_fringe(self):
        # Two-path fringe |1 + r e^{j k dL}|^2 = 1 + r^2 + 2r cos(k dL): one tone swings by +-2r;
        # the 16-tone power mean converges to the incoherent sum 1 + r^2.
        from rover.sensing import combine_bins
        k=2*np.pi*np.arange(2500,6500,250)/343.;r=.6
        for dL in (.7,1.3,2.1):
            a=np.abs(1+r*np.exp(1j*k*dL))
            self.assertLess(abs(combine_bins(a,0.)**2-(1+r*r)),.2*2*r)

    def test_apply_bins_replaces_amplitudes_and_checks_seq(self):
        from rover.sensing import apply_bins
        fields=parse_v2(encode_v2([5,100000,280000,300000,-50,50,100,100,1,1,200,200,1]))
        out=apply_bins(fields,(5,np.array([0.,9.]),np.array([3.,0.]),0.,0.),[0,1])
        self.assertEqual((out[6],out[7]),(9.,0.));self.assertEqual(out[0],5)
        with self.assertRaises(ValueError):apply_bins(fields,(6,np.ones(2),np.ones(2),0.,0.),None)

    def test_tone_frequencies_from_config_line(self):
        from rover.sensing import tone_frequencies
        f=tone_frequencies('C2,fs=16000,N=512,tones=16,tone_k=80:200,noise_bins=16,noise_k=84:204,window=hann')
        self.assertEqual(len(f),16);self.assertEqual((f[0],f[6],f[-1]),(2500.,4000.,6250.))
        self.assertIsNone(tone_frequencies('C2,fs=16000,N=512,tone=4000,reference=3000,settle_ms=40'))

    def test_kappa_rescales_bearing_about_horn_centre(self):
        cfg=dict(self.cfg,bearing_domain_deg=40)
        p=perfect_pair(cfg,beta=.1,phi=.05)
        b1=estimate(p,cfg)[0].y[1];b2=estimate(p,dict(cfg,bearing_gain_correction=.5))[0].y[1]
        self.assertAlmostEqual(b1,.1,places=9);self.assertAlmostEqual(b2-.05,2*(b1-.05),places=9)

    def test_config_rejects_bad_kappa_and_weights(self):
        import json
        base=json.loads((self.ROOT/'Config/measured_multitone.json').read_text(encoding='utf-8'))
        for change in ({'bearing_gain_correction':0.},{'bin_weights':[]},{'bin_weights':[1,-1]},{'bin_weights':'x'}):
            with tempfile.TemporaryDirectory() as d:
                path=Path(d)/'c.json';path.write_text(json.dumps(dict(base,**change)),encoding='utf-8')
                with self.assertRaises(ValueError):load_config(path)

    def test_bearing_cal_recovers_kappa_and_offset(self):
        from rover.bearing_cal import fit_correction,pose_points
        e=np.arange(-30,31,7.5);rng=np.random.default_rng(3)
        points=[{'e_true':x,'e_meas':.7*x-4+rng.normal(0,1.)} for x in e]
        fit=fit_correction(points)
        self.assertAlmostEqual(fit['kappa'],.7,delta=.05);self.assertAlmostEqual(fit['offset_deg'],-4,delta=1.)
        self.assertTrue(fit_correction(points[:2])['slope_fixed'])
        # pooling power-averages files of the same pose: A-^2 = {1, 9}, A+^2 = {9, 1} -> zero bearing
        def rows(am,ap,src):
            return [{'flags':'1','beta_true':'0','phi_c':'0','dlt':'50','rho_true':'1','A_m':am,'A_p':ap,'_source':src}]
        pooled=pose_points([rows(1,3,'a'),rows(3,1,'b')],self.cfg,pool=True)
        self.assertEqual(len(pooled),1);self.assertAlmostEqual(pooled[0]['e_meas'],0.)
        self.assertEqual(len(pose_points([rows(1,3,'a'),rows(3,1,'b')],self.cfg)),2)

    def test_multitone_wav_block_matches_firmware_bins(self):
        import importlib.util
        spec=importlib.util.spec_from_file_location('make_tone',self.ROOT/'Tools/make_tone.py')
        tool=importlib.util.module_from_spec(spec);spec.loader.exec_module(tool)
        freqs=tool.tone_list(2500,250,16);self.assertEqual(freqs[6],4000)
        x,_=tool.schroeder_block(freqs,16000,.9);x=np.array(x)
        self.assertAlmostEqual(abs(x).max(),.9)
        X=np.abs(np.fft.rfft(x))*2/len(x)
        np.testing.assert_allclose(X[freqs],X[freqs][0],rtol=1e-9)
        self.assertLess(np.delete(X,freqs).max(),1e-9)
        # Each tone is an integer multiple of the firmware bin width (16000/512 = 31.25 Hz)
        self.assertTrue(all((f*512)%16000==0 for f in freqs))


class PiCarHardwareTests(unittest.TestCase):
    """SunFounder_PiCar specifics: filedb last-line bug, missing-file defaults, turn() clamp."""
    GOOD='# File based database\n\nturning_offset = 7\n\nforward_A = 0\n\nforward_B = 1\n\n# requires a newline after forward_B\n'

    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.dir=Path(self.tmp.name)
        self.db=self.dir/'config';self.db.write_text(self.GOOD,encoding='utf-8')
        evidence=self.dir/'evidence.json';evidence.write_text('{}',encoding='utf-8')
        cfg=load_config()
        cfg.update(hardware_ready=True,hardware={'speed_table':[[.05,20],[.2,50],[.4,90]],
            'steering_table':[[-30.,125],[0.,90],[30.,55]],'picar_database':str(self.db.resolve()),
            'turning_offset_at_calibration':7,'sensor_holdout_passed':True,'actuator_calibration_passed':True,
            'stop_test_passed':True,'wheels_lifted_passed':True,'evidence_files':[str(evidence)]})
        self.cfg=cfg

    def tearDown(self):self.tmp.cleanup()

    def test_complete_measured_hardware_passes(self):
        from rover.hardware import read_picar_database
        self.assertEqual(read_picar_database(self.db),{'turning_offset':7,'forward_A':0,'forward_B':1})
        validate_hardware(self.cfg)

    def test_key_on_last_line_is_rejected(self):
        # picar.filedb.get() iterates range(len(lines)-1): the last line is never read
        from rover.hardware import read_picar_database
        self.db.write_text('turning_offset = 7\nforward_A = 0\nforward_B = 0\n',encoding='utf-8')
        with self.assertRaises(ValueError):read_picar_database(self.db)

    def test_missing_relative_or_bad_database_is_rejected(self):
        from rover.hardware import read_picar_database
        for bad in [self.dir/'nope','config']:
            with self.assertRaises(ValueError):read_picar_database(bad)
        self.db.write_text(self.GOOD.replace('forward_A = 0','forward_A = 2'),encoding='utf-8')
        with self.assertRaises(ValueError):read_picar_database(self.db)

    def test_steering_clamp_and_offset_change_block_motion(self):
        c=dict(self.cfg,hardware=dict(self.cfg['hardware'],steering_table=[[-30.,140],[0.,90],[30.,55]]))
        with self.assertRaises(ValueError):validate_hardware(c)
        c=dict(self.cfg,hardware=dict(self.cfg['hardware'],turning_offset_at_calibration=3))
        with self.assertRaises(ValueError):validate_hardware(c)


class MultipathModelTests(unittest.TestCase):
    """Simulator fringe/room error field, calibrated to Phase B s1."""
    def setUp(self):self.cfg=load_config(REPO/'Config/measured_horn12.json')

    def bearing_sd(self,**par):
        from rover.simulation import MultipathModel,FRINGE_DEFAULTS
        sds=[]
        for seed in range(4):
            mp=MultipathModel(dict(FRINGE_DEFAULTS,**par),self.cfg,seed);rng=np.random.default_rng(seed);b=[];r=[]
            for _ in range(1500):
                f=rng.uniform(-3,3,2);t=f+rng.uniform(.5,1.5,2);gp,gm=mp.gain(1,f,t),mp.gain(-1,f,t)
                b.append(mp.h_deg*np.log(gp/gm));r.append(.5*np.log(gp*gm))
            sds.append((np.std(b),np.std(r)))
        return np.mean(sds,axis=0)

    def test_field_statistics_match_calibration(self):
        b,r=self.bearing_sd(fringe_ln_sd=.144);self.assertAlmostEqual(b,12.,delta=2.);self.assertAlmostEqual(r,.102,delta=.015)
        b,r=self.bearing_sd(room_bearing_sd_deg=23.);self.assertAlmostEqual(b,23.,delta=4.);self.assertLess(r,1e-9)

    def test_fringe_decorrelates_over_its_length_and_is_seeded(self):
        from rover.simulation import RandomField
        f=RandomField(np.random.default_rng(1),.043);g=RandomField(np.random.default_rng(1),.043)
        self.assertEqual(f([0,0,1,0]),g([0,0,1,0]))
        rng=np.random.default_rng(2);p=rng.uniform(-2,2,(3000,4))
        near=np.corrcoef([f(x) for x in p],[f(x+[.002,0,0,0]) for x in p])[0,1]
        far=np.corrcoef([f(x) for x in p],[f(x+[.2,0,0,0]) for x in p])[0,1]
        self.assertGreater(near,.9);self.assertLess(abs(far),.15)

    def test_disabled_by_default_and_scenario_runs(self):
        from rover.simulation import run_simulation
        self.assertGreater(self.cfg['fringe_ln_sd'],0)              # horn12 config carries the s1 estimates
        c=dict(self.cfg,duration=8.,fringe_ln_sd=0.,room_bearing_sd_deg=0.)
        base=load_config()                                          # simulation.json: no multipath keys -> off
        self.assertNotIn('fringe_ln_sd',base)
        self.assertEqual(run_simulation(c,'nominal',3,False)[0],run_simulation(dict(c,fringe_length_m=.1),'nominal',3,False)[0])
        m,_=run_simulation(c,'fringe_room_s1',3,False)
        self.assertNotEqual(m,run_simulation(c,'nominal',3,False)[0]);self.assertIn('tail_bearing_rms_deg',m)


class IdentifyTests(unittest.TestCase):
    """rover.identify: Phase D run modes (fake PiCar, scripted operator) and fits (synthetic truth)."""

    class Wheels:
        def __init__(self):self.log=[];self.speed_log=[];self.turning_offset=7;self.forward_A=0;self.forward_B=1
        def turn(self,a):self.log.append(('turn',a))
        def forward(self):self.log.append(('forward',))
        def stop(self):self.log.append(('stop',))
        def __setattr__(self,k,v):
            if k=='speed':self.__dict__.setdefault('speed_log',[]).append(v)
            object.__setattr__(self,k,v)

    @staticmethod
    def script(*answers):
        it=iter(answers);return lambda prompt='':next(it)

    def test_speed_fit_separates_steady_speed_from_transients(self):
        from rover.identify import fit_speed
        rng=np.random.default_rng(1);rows=[]
        for pwm,v in [(30,.12),(50,.25),(80,.41)]:
            for T in (2.,4.):
                for r in range(3):rows.append({'pwm':pwm,'duration_s':T,'distance_m':v*(T-.3)+.04+rng.normal(0,.005)})
        fit=fit_speed(rows)
        np.testing.assert_allclose([f['speed_mps'] for f in fit],[.12,.25,.41],atol=.01)
        with self.assertRaises(ValueError):fit_speed([r for r in rows if r['duration_s']==2.])

    def test_tables_check_monotonicity_and_left_sign(self):
        from rover.identify import tables
        speed=[{'pwm':30,'speed_mps':.1},{'pwm':50,'speed_mps':.25},{'pwm':80,'speed_mps':.4}]
        steer=[{'servo':s,'wheel_deg':(90-s)*.6} for s in range(50,131,10)]
        hw,problems=tables(speed,steer)
        self.assertEqual(problems,[]);self.assertEqual(hw['speed_table'][0],[.1,30])
        self.assertEqual(hw['steering_table'][0][1],130);self.assertAlmostEqual(hw['max_steer_deg'],24.)
        _,problems=tables([dict(r,speed_mps=.5-r['speed_mps']) for r in speed],[dict(r,wheel_deg=-r['wheel_deg']) for r in steer])
        self.assertEqual(len(problems),2)

    def test_speed_step_and_braking_fit(self):
        from rover.identify import fit_speed_step,first_order_position
        v,tau,theta,a,t_step,t_stop=.3,.25,.06,1.2,1.,4.
        t=np.arange(0,6,1/60);x=np.zeros_like(t)
        on=(t>=t_step)&(t<=t_stop);x[on]=first_order_position(t[on]-t_step,v,tau,theta)
        x_stop=first_order_position(np.array([t_stop-t_step]),v,tau,theta)[0];s=t[t>t_stop]-t_stop
        x[t>t_stop]=x_stop+np.where(s<v/a,v*s-a*s*s/2,v*v/(2*a))
        fit=fit_speed_step(t,x+.002*np.random.default_rng(2).normal(size=len(t)),t_step,t_stop)
        self.assertAlmostEqual(fit['speed_mps'],v,delta=.01);self.assertAlmostEqual(fit['tau_speed_s'],tau,delta=.05)
        self.assertAlmostEqual(fit['brake_decel_mps2'],a,delta=.15)

    def test_steer_step_fit(self):
        from rover.identify import fit_steer_step
        t=np.arange(0,2,1/60);d=np.where(t<.53,0,20*(1-np.exp(-np.maximum(t-.53,0)/.08)))
        fit=fit_steer_step(t,d,.5)
        self.assertAlmostEqual(fit['step_deg'],20,delta=.5);self.assertAlmostEqual(fit['tau_steer_s'],.08,delta=.01)
        self.assertAlmostEqual(fit['dead_time_s'],.03,delta=.01)

    def test_speed_runs_cover_plan_and_always_stop(self):
        from rover.identify import run_speed
        front,back=self.Wheels(),self.Wheels()
        answers=[]
        for i in range(2*2*1):answers+=['', '2' if i==0 else '', '0.5']
        rows=run_speed(front,back,[30,50],[2.,4.],1,self.script(*answers),sleep=lambda s:None)
        self.assertEqual(sorted((r['pwm'],r['duration_cmd_s']) for r in rows),[(30,2.),(30,4.),(50,2.),(50,4.)])
        self.assertEqual({r['battery_leds'] for r in rows},{'2'})
        self.assertEqual(back.speed_log[-1],0);self.assertEqual(back.log[-1],('stop',))
        def boom(_):raise KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):run_speed(front,back,[30],[2.,4.],1,self.script('','2'),sleep=boom)
        self.assertEqual(back.speed_log[-1],0)

    def test_step_sequence_is_logged_from_sync_flick(self):
        from rover.identify import run_step,SYNC_FLICK
        front,back=self.Wheels(),self.Wheels();clock=iter(np.arange(0,100,.5))
        ev=run_step(front,back,'speed',45,3.,90,70,1.,sleep=lambda s:None,clock=lambda:next(clock))
        self.assertEqual([e['event'] for e in ev],['sync_flick','sync_back','speed_step_pwm_45','stop'])
        self.assertIn(('turn',SYNC_FLICK),front.log);self.assertEqual(back.speed_log[-1],0)

    def test_latency_from_fake_serial(self):
        from rover.identify import run_latency,latency_summary
        t={'now':0.}
        class Ser:
            in_waiting=0
            def __init__(self):self.out=b'';self.seq=0;self.next=.3
            def write(self,b):
                if b==b'?\n':self.out+=b'' ;self.reply=t['now']+.004
            def read(self,n):
                t['now']+=.01;data=b''
                if getattr(self,'reply',None) is not None and t['now']>=self.reply:data+=b'C2,fs=16000\n';self.reply=None
                if t['now']>=self.next:
                    te=int(self.next*1e6);data+=(encode_v2([self.seq,te-200000,te-20000,te,-50,50,30,30,1,1,600,600,1])+'\n').encode()
                    self.seq+=1;self.next+=.477
                return data
        rtts,arr=run_latency(Ser(),10.,clock=lambda:t['now'])
        s=latency_summary(rtts,arr)
        self.assertGreater(s['pings'],20);self.assertGreater(s['packets'],15)
        self.assertLessEqual(s['rtt_min_s'],.02);self.assertLess(s['jitter_p95_s'],.02)
        self.assertAlmostEqual(s['transport_delay_s'],s['rtt_min_s']/2+s['jitter_p95_s'])

    def test_cli_refuses_motion_without_drive_confirmation_or_valid_limits(self):
        import sys,types
        from unittest.mock import patch
        import rover.identify as ident
        with tempfile.TemporaryDirectory() as d:
            db=Path(d)/'config';db.write_text(PiCarHardwareTests.GOOD,encoding='utf-8');opened=[]
            fake=types.SimpleNamespace(setup=lambda:opened.append(1),
                front_wheels=types.SimpleNamespace(Front_Wheels=lambda db:self.Wheels()),
                back_wheels=types.SimpleNamespace(Back_Wheels=lambda db:self.Wheels()))
            base=['steer','--picar-db',str(db.resolve()),'--notes','t']
            with patch.dict(sys.modules,{'picar':fake}),patch.object(ident,'create_run',lambda label,cfg:Path(d)):
                for argv in [base,['steer','--picar-db','config','--notes','t','--drive'],base+['--drive','--servos','40','90'],
                             ['speed','--picar-db',str(db.resolve()),'--notes','t','--drive','--pwm','90'],
                             ['speed','--picar-db',str(db.resolve()),'--notes','t','--drive','--durations','3']]:
                    with self.assertRaises((SystemExit,ValueError)):ident.main(argv,ask=self.script('go'))
                with self.assertRaises(SystemExit):ident.main(base+['--drive'],ask=self.script('no'))
                self.assertEqual(opened,[])                                  # nothing was ever powered
                ident.main(base+['--drive','--servos','80','100','--repeats','1'],ask=self.script('go','8','-6'))
                self.assertEqual(opened,[1])
                with (Path(d)/'steer_points.csv').open() as f:rows=list(csv.DictReader(f))
                self.assertEqual([(r['servo'],r['wheel_deg']) for r in rows],[('80','8.0'),('100','-6.0')])

    def test_combine_builds_proposed_vehicle(self):
        import json
        from rover.identify import combine,write_rows
        with tempfile.TemporaryDirectory() as d:
            a=Path(d)/'speed';a.mkdir();b=Path(d)/'steer';b.mkdir();c=Path(d)/'lat';c.mkdir();e=Path(d)/'step';e.mkdir()
            write_rows(a/'speed_runs.csv',[{'pwm':p,'duration_s':T,'distance_m':v*T}
                                           for p,v in [(30,.1),(50,.2),(80,.35)] for T in (2.,4.,4.)])
            write_rows(b/'steer_points.csv',[{'servo':s,'wheel_deg':(90-s)*.5,'direction':'up'} for s in (60,90,120)])
            (c/'latency.json').write_text(json.dumps({'transport_delay_s':.012}),encoding='utf-8')
            (e/'step_fit.json').write_text(json.dumps({'tau_speed_s':.3,'brake_decel_mps2':.9}),encoding='utf-8')
            r=combine([a,b,c,e])
            self.assertEqual(r['problems'],[]);self.assertAlmostEqual(r['vehicle']['max_speed'],.35)
            self.assertEqual(r['vehicle']['transport_delay'],.012);self.assertEqual(r['vehicle']['braking_deceleration'],.9)
            self.assertEqual(r['hardware']['steering_table'][0],[-15.,120])


class PhaseETests(unittest.TestCase):
    """Phase E design helpers: delay, margins, structure, observer, tier setup."""
    def setUp(self):self.cfg=load_config(REPO/'Config/phase_e.json')

    def test_effective_delay_and_margins_shrink_with_delay(self):
        from rover.phase_e import effective_delay,loop_margins
        c=self.cfg;self.assertAlmostEqual(effective_delay(c),c['transport_delay']+c['pair_gap']/2+c['measurement_period']/2+c['dt']/2)
        K=design(c,'lqi')['K'];m0=loop_margins(K,c,T=0.);m1=loop_margins(K,c)
        for ch in (0,1):
            self.assertGreater(m0[ch]['pm_deg'],m1[ch]['pm_deg']);self.assertGreater(m1[ch]['dm_s'],effective_delay(c))
            self.assertGreaterEqual(m1[ch]['disk'],.5)
            # delay margin consistency: adding exactly the delay margin brings the phase margin to ~0
            m2=loop_margins(K,c,T=effective_delay(c)+m1[ch]['dm_s'])
            self.assertLess(abs(m2[ch]['pm_deg']),3.)

    def test_structure_drops_rank_when_stopped(self):
        from rover.phase_e import gramians
        wc,wo,rc,ro=gramians(self.cfg,self.cfg['nominal_speed']);self.assertEqual((rc,ro),(3,3));self.assertGreater(wo,0)
        wc0,wo0,rc0,ro0=gramians(self.cfg,0.);self.assertEqual((rc0,ro0),(2,2));self.assertLess(wo0,1e-9)

    def test_observer_is_stable_and_faster_than_controller(self):
        from rover.phase_e import design_observer
        L,z,s=design_observer(self.cfg,self.cfg['measurement_period'])
        self.assertLess(np.abs(z).max(),1.)
        d=design(self.cfg,'lqi');sc=np.log(np.linalg.eigvals(d['Ad']-d['Bd']@d['K']).astype(complex))/self.cfg['dt']
        self.assertLess(np.sort(s.real)[0],np.sort(sc.real)[0])        # fastest estimate faster than the fastest control mode
        # the slowest (heading/turn-rate) observer mode is set by the weak observability of eps: faster target -> faster mode
        _,_,s2=design_observer(dict(self.cfg,nominal_speed=2*self.cfg['nominal_speed']),self.cfg['measurement_period'])
        self.assertLess(np.max(s2.real),np.max(s.real))

    def test_tier_separations_clear_the_governor(self):
        from rover.phase_e import tier_spec
        c=self.cfg;floor=c['clearance']+c['stop_margin']
        for tier in (1,2,3):
            spec,over=tier_spec(tier,'none');d=over.get('desired_range',c['desired_range'])
            self.assertGreater(d-3*c['range_noise_floor_rel']*d,floor)

    def test_chapter6_lqi_lqr_lqe_consistency(self):
        from rover.phase_e_course import lqi,lqr,lqe,model
        c=self.cfg;K,P,Aa,Ba=lqi(c)
        self.assertTrue(np.all(np.linalg.eigvalsh((P+P.T)/2)>0));self.assertLess(np.linalg.eigvals(Aa-Ba@K).real.max(),0)
        Kd=design(c,'lqi')['K']                                    # discrete runtime design: same Q,R, z = +int(e)
        np.testing.assert_allclose(K[:,:3],Kd[:,:3],rtol=.03,atol=1e-6);np.testing.assert_allclose(K[:,3],-Kd[:,3],rtol=.03,atol=1e-6)
        a,A,B,E,C=model(c);K3,_=lqr(A,B,np.diag(c['lqr_q'][:3]),np.diag(c['lqr_r']))
        self.assertAlmostEqual(.05/abs(K3[0,0]),.102,delta=.002)  # LQR steady offset under a 0.05 m/s target step
        Ao=np.block([[A,E],[np.zeros((2,5))]]);Co=np.hstack([C,np.zeros((2,2))])
        L1,_=lqe(Ao,np.eye(5),Co,np.diag(c['observer_qw']),np.eye(2)*.01);L2,_=lqe(Ao,np.eye(5),Co,np.diag(c['observer_qw']),np.eye(2))
        self.assertGreater(np.abs(L1).sum(),np.abs(L2).sum())     # lower sensor noise -> larger Kalman gain

    def test_initial_range_offset_is_used(self):
        from rover.simulation import run_simulation
        c=dict(self.cfg,duration=.2)
        _,rows=run_simulation(c,{'initial_range_offset':1.0},1,True)
        self.assertAlmostEqual(rows[0][1],c['desired_range']+1.0,delta=.11)


class HornTuningTests(unittest.TestCase):
    """horn12 profile, pre-emphasised beacon and the per-tone (BLUE) bearing model."""
    ROOT=REPO

    def setUp(self):
        self.cfg=load_config(self.ROOT/'Config/measured_multitone.json')
        import importlib.util
        def tool(name):
            spec=importlib.util.spec_from_file_location(name,self.ROOT/f'Tools/{name}.py')
            m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
        self.make_tone,self.beacon_spec=tool('make_tone'),tool('beacon_spec')
        f=np.array(self.beacon_spec.PROFILES['horn12'])
        # synthetic per-tone lines: L_k = s_k e + c_k; tone 3 inverted, tone 5 flat
        s=np.full(len(f),2*50/77**2);s[3]*=-1;s[5]=0.
        self.model={'tone_hz':f.tolist(),'slope_per_deg':np.where(s==0,1e-3,s).tolist(),'intercept':[.05*k for k in range(len(f))],
                    'weight':[0. if k in (3,5) else 1. for k in range(len(f))],'delta_deg':50.}
        self.s=s;self.f=f

    def firmware_profile(self,name):
        import re
        src=(self.ROOT/'firmware/esp32_acoustic_v2/esp32_acoustic_v2.ino').read_text(encoding='utf-8')
        block=src.split(f'PROFILE_NAME="{name}"')[1]
        tones=[int(v) for v in re.search(r'TONE_K\[\]=\{([^}]*)\}',block).group(1).split(',')]
        noise=[int(v) for v in re.search(r'NOISE_K\[\]=\{([^}]*)\}',block).group(1).split(',')]
        return tones,noise

    def test_horn12_profile_matches_firmware_and_avoids_khz_lines(self):
        tones,noise=self.firmware_profile('horn12')
        np.testing.assert_allclose([k*31.25 for k in tones],self.beacon_spec.PROFILES['horn12'])
        for k in tones+noise:self.assertNotIn(k%32,(31,0,1))
        self.assertFalse(set(tones)&set(noise))
        self.assertEqual(self.firmware_profile('wide16')[0],list(range(80,201,8)))

    def test_half_hz_tones_and_preemphasis_levels(self):
        f=self.beacon_spec.PROFILES['horn12'];g=np.linspace(-6,0,len(f))
        self.assertEqual(self.make_tone.block_seconds(f),2);self.assertEqual(self.make_tone.block_seconds([4000]),1)
        x,scale=self.make_tone.schroeder_block(f,16000,.9,g.tolist());x=np.array(x)
        self.assertAlmostEqual(abs(x).max(),.9)
        X=np.abs(np.fft.rfft(x))*2/len(x);idx=(np.array(f)*2).astype(int)   # 2 s block: 0.5 Hz resolution
        np.testing.assert_allclose(20*np.log10(X[idx]/scale),g,atol=1e-6)
        self.assertLess(np.delete(X,idx).max(),1e-9)

    def test_beacon_spec_inverts_response_with_boost_limit(self):
        freqs=np.array([3000.,4000.,5000.]);power=10**(np.array([0.,-6.,-20.])/10)
        resp,gains=self.beacon_spec.spec_for([3000.,4000.,4500.],freqs,power,max_boost=10.)
        np.testing.assert_allclose(resp,[0.,-6.,-13.])
        np.testing.assert_allclose(gains,[-10.,-4.,0.])   # 13 dB needed at 4.5 kHz, capped at 10

    def test_per_tone_bearing_ignores_zero_weight_tones(self):
        from rover.sensing import per_tone_bearing
        e=12.;L=self.s*e+np.array(self.model['intercept']);L[3]+=5;L[5]-=5     # junk on unused tones
        minus=np.full(len(L),100.);plus=minus*np.exp(L)
        self.assertAlmostEqual(per_tone_bearing(minus,plus,0.,0.,self.model),e,places=6)
        with self.assertRaises(ValueError):per_tone_bearing(minus[:-1],plus[:-1],0.,0.,self.model)

    def test_apply_bin_model_reproduces_bearing_through_estimate(self):
        from rover.sensing import apply_bin_model,combine_bins
        cfg=dict(self.cfg,bin_model=self.model,bearing_domain_deg=40)
        e=-15.;L=self.s*e+np.array(self.model['intercept']);minus=np.full(len(L),100.);plus=minus*np.exp(L)
        fields=parse_v2(encode_v2([3,100000,505000,525000,-50,50,1,1,1,1,200,200,1]))
        out=apply_bin_model(fields,(3,minus,plus,.5,.5),self.model,cfg)
        self.assertAlmostEqual(out[6]*out[7],combine_bins(minus,.5)*combine_bins(plus,.5),places=9)
        pair=DeviceClock(.04).convert(out,10.)
        self.assertAlmostEqual(np.rad2deg(estimate(pair,cfg)[0].y[1]),e,places=4)  # noise subtraction shifts L by ~1e-5
        bad=parse_v2(encode_v2([3,100000,505000,525000,-30,30,1,1,1,1,200,200,1]))
        with self.assertRaises(ValueError):apply_bin_model(bad,(3,minus,plus,.5,.5),self.model,cfg)

    def test_config_validates_bin_model(self):
        import json
        base=json.loads((self.ROOT/'Config/measured_multitone.json').read_text(encoding='utf-8'))
        good=dict(base,bin_model=self.model)
        bads=[dict(good,bin_model=dict(self.model,weight=[1.])),dict(good,bin_model=dict(self.model,weight=[0.]*12)),
              dict(good,bearing_gain_correction=.8),dict(good,boresight_deg=2.),
              dict(good,bin_model={k:v for k,v in self.model.items() if k!='delta_deg'})]
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'c.json';path.write_text(json.dumps(good),encoding='utf-8');load_config(path)
            for b in bads:
                path.write_text(json.dumps(b),encoding='utf-8')
                with self.assertRaises(ValueError):load_config(path)

    def test_fit_tone_model_recovers_lines_and_drops_inverted_tones(self):
        from rover.bearing_cal import fit_tone_model,validate_tone_model
        rng=np.random.default_rng(5);f=self.f;c=np.array(self.model['intercept']);points=[]
        for e in np.arange(-20,31,5.):
            L=self.s*e+c+rng.normal(0,.02,len(f))
            pair_L=L+rng.normal(0,.01,(20,len(f)));minus=np.full(len(f),30.)
            points.append({'e_true':e,'delta':50.,'tone_hz':f.tolist(),'L':L,'pair_L':pair_L,'pairs':20,
                           'pair_bins':[(minus,minus*np.exp(l),0.,0.) for l in pair_L]})
        model,table=fit_tone_model(points,self.cfg)
        np.testing.assert_allclose([t['slope_per_deg'] for t in table],self.s,atol=2e-3)
        self.assertAlmostEqual(table[3]['kappa'],-1.,delta=.1)
        self.assertLess(model['weight'][5],1e-3)                 # flat tone: no weight
        kept,_=fit_tone_model(points,self.cfg,min_kappa=.3)
        self.assertEqual((kept['weight'][3],kept['weight'][5]),(0.,0.))
        r=validate_tone_model(points,kept)
        self.assertLess(r['pose_power_mean']['rms_deg'],1.);self.assertLess(r['pair_mean']['rms_deg'],1.)
        with self.assertRaises(ValueError):fit_tone_model(points[:2],self.cfg)


class ReviewFixTests(unittest.TestCase):
    """28 Nov review: serial handshake, N-to-amplitude noise scale, simulator range terms, re-zero."""
    class FakeSerial:
        def __init__(self, script, log):
            self.lines = list(script); self.log = log; self.buf = b''; self.timeout = None; self.write_timeout = None

        def reset_input_buffer(self): self.buf = b''

        def write(self, data): self.log.append(data)

        @property
        def in_waiting(self):
            if not self.buf and self.lines: self.buf = self.lines.pop(0)
            return len(self.buf)

        def read(self, n):
            if not self.buf and self.lines: self.buf = self.lines.pop(0)
            out, self.buf = self.buf[:n], self.buf[n:]
            return out

        def close(self): pass

    @staticmethod
    def _clock():
        t = [0.]
        def clock():
            t[0] += .01
            return t[0]
        return clock

    GARBAGE = bytes([0x70, 0x0c, 0xff, 0x70, 0x0c, 0x0a])   # what a wrong effective baud looks like

    def test_link_sends_leading_newline_and_retries_garbage(self):
        from rover.link import open_link
        good = encode_v2([5, 1000, 1405000, 1450000, -50., 50., 20., 21., 1., 1., 300, 310, 1]).encode() + b'\n'
        log = []; scripts = [[self.GARBAGE]*50, [bytes([0, 0]) + b'R2,4\n', good]]
        ser, lines = open_link('X', 'P0\nD50', serial_factory=lambda *a, **k: self.FakeSerial(scripts.pop(0), log),
                               clock=self._clock(), sleep=lambda s: None, handshake_s=.3)
        self.assertEqual(log[0], b'\nP0\nD50\n?\n')
        self.assertEqual(len(log), 2)
        self.assertTrue(any(t.startswith('R2,5') for _, t in lines))

    def test_link_reports_open_failure_and_wrong_baud(self):
        from rover.link import open_link, LinkError
        calls = []
        def factory(*a, **k):
            calls.append(1)
            if len(calls) == 1:
                raise OSError('port busy')
            return self.FakeSerial([self.GARBAGE]*50, [])
        with self.assertRaises(LinkError) as ctx:
            open_link('X', 'P0', serial_factory=factory, clock=self._clock(), sleep=lambda s: None, handshake_s=.2)
        msg = str(ctx.exception)
        self.assertIn('open failed', msg); self.assertIn('wrong effective baud', msg); self.assertEqual(len(calls), 3)

    def test_noise_scale_defaults_to_raw_N(self):
        cfg = load_config(REPO/'Config/measured_sensor.json')
        loud = Pair(1, 0., .4, np.deg2rad(-50), np.deg2rad(50), 60., 62., 8., 8., 1)   # rho_hat ~ 1.1 m
        R_raw = estimate(loud, cfg)[0].covariance
        R_scaled = estimate(loud, dict(cfg, noise_to_amplitude_sd=.3))[0].covariance
        self.assertTrue(np.all(np.diag(R_scaled) < np.diag(R_raw)))
        quiet = Pair(1, 0., .4, np.deg2rad(-50), np.deg2rad(50), 60., 62., .1, .1, 1)   # N below the floor
        np.testing.assert_allclose(estimate(quiet, cfg)[0].covariance,
                                   estimate(quiet, dict(cfg, noise_to_amplitude_sd=.3))[0].covariance)

    def test_simulator_range_terms_are_opt_in(self):
        import json, os, tempfile
        from rover.simulation import run_simulation, SCENARIOS, MultipathModel, FRINGE_DEFAULTS, S1_RANGE_BIAS_TABLE
        cfg = load_config(REPO/'Config/phase_e.json')
        base, _ = run_simulation(cfg, dict(SCENARIOS['fringe_room_s1']), 3, False)
        same, _ = run_simulation(cfg, dict(SCENARIOS['fringe_room_s1'], room_range_ln_sd=0.), 3, False)
        self.assertEqual(base, same)
        mp = MultipathModel(dict(FRINGE_DEFAULTS), cfg, 1, S1_RANGE_BIAS_TABLE)
        g = mp.gain(1, np.zeros(3), np.array([2., 0., 0.]))
        self.assertAlmostEqual(g, np.exp(.281), places=9)
        self.assertAlmostEqual(mp.gain(-1, np.zeros(3), np.array([2., 0., 0.])), g, places=12)   # range only
        with tempfile.NamedTemporaryFile('w', suffix='.json', delete=False) as f:
            json.dump(dict(cfg, range_bias_table=[[1., 0.], [.5, 0.]]), f)
        try:
            with self.assertRaises(ValueError):
                load_config(f.name)
        finally:
            os.unlink(f.name)

    def test_rezero_shifts_bearing_exactly(self):
        import importlib.util
        from rover.sensing import per_tone_bearing
        spec = importlib.util.spec_from_file_location('rezero', REPO/'Tools/rezero_bin_model.py')
        rz = importlib.util.module_from_spec(spec); spec.loader.exec_module(rz)
        model = load_config(REPO/'Config/measured_config.json')['bin_model']
        rng = np.random.default_rng(0); m = len(model['tone_hz'])
        bm, bp = rng.uniform(10, 40, m), rng.uniform(10, 40, m)
        e0 = per_tone_bearing(bm, bp, 1., 1., model)
        e1 = per_tone_bearing(bm, bp, 1., 1., rz.shifted(model, -14.7))
        self.assertAlmostEqual(e1-e0, 14.7, places=9)


class ApproachDesignTests(unittest.TestCase):
    """Tier 1 state feedback on the LTV approach model (28 Nov)."""
    def setUp(self):
        self.cfg = load_config(REPO/'Config/measured_config.json')

    def test_gains_closed_form(self):
        from rover.model import approach_gains
        lr, lb = self.cfg['approach_design']['range_rate'], self.cfg['approach_design']['bearing_rate']
        rho, v = 1.2, .2; a = v/rho; g = 1+self.cfg['horn_offset_m']/rho
        k_r, k_b = approach_gains(self.cfg, rho, v, 'lqi')
        self.assertAlmostEqual(k_r, lr)
        self.assertAlmostEqual(a-g*k_b, -np.sqrt(a*a+g*g*lb*lb))     # frozen closed-loop bearing pole
        k_r, k_b = approach_gains(self.cfg, rho, v, 'place')
        self.assertAlmostEqual(a-g*k_b, -lb)
        legacy = {k: v_ for k, v_ in self.cfg.items() if k != 'approach_design'}
        self.assertEqual(approach_gains(legacy, rho, v, 'lqi'),
                         (self.cfg['approach_range_gain'], self.cfg['approach_bearing_gain']))

    def test_lqr_solves_scalar_care(self):
        from scipy.linalg import solve_continuous_are
        from rover.model import approach_gains
        lb = self.cfg['approach_design']['bearing_rate']
        for rho, v in ((5., 0.), (1.5, .15), (.75, .203)):
            a = v/rho; g = 1+self.cfg['horn_offset_m']/rho
            P = solve_continuous_are(np.array([[a]]), np.array([[-g]]), np.array([[lb*lb]]), np.array([[1.]]))
            k_care = g*float(P[0, 0])   # K = R^-1 B^T P with B = -g gives omega = g P beta
            self.assertAlmostEqual(approach_gains(self.cfg, rho, v, 'lqi')[1], k_care, places=9)

    def test_baseline_differs_only_with_design(self):
        from rover.simulation import SCENARIOS
        spec = dict(SCENARIOS['stationary_target'], initial_range_offset=.75)
        def traj(cfg, ctrl):
            return [r[:9] for r in run_simulation(dict(cfg, controller=ctrl, desired_range=1.), dict(spec), 3001, True)[1]]
        self.assertNotEqual(traj(self.cfg, 'lqi'), traj(self.cfg, 'bearing_only'))
        legacy = {k: v_ for k, v_ in self.cfg.items() if k != 'approach_design'}
        self.assertEqual(traj(legacy, 'lqi'), traj(legacy, 'bearing_only'))   # validate.py's shared-law convention

    def test_designed_law_meets_o5_and_legacy_does_not(self):
        from rover.phase_e import approach_margins, approach_laws, approach_meets_o5, largest_bearing_rate, APPROACH_SPEC
        self.assertEqual(APPROACH_SPEC['pm_deg'], 45.)                     # progress-report O5
        laws = approach_laws(self.cfg)
        self.assertTrue(approach_meets_o5(self.cfg, *laws['LQR (lqi)']))   # nominal and x1.5 lags
        self.assertTrue(approach_meets_o5(self.cfg, *laws['pole placement']))
        self.assertFalse(approach_margins(self.cfg, *laws['legacy fixed'])['meets_spec'])
        self.assertEqual(largest_bearing_rate(self.cfg), self.cfg['approach_design']['bearing_rate'])

    def test_command_returns_plain_floats_while_tracking(self):
        from rover.controller import Tracker
        cfg = dict(self.cfg, mission='approach', desired_range=.8, controller='lqi')
        tr = Tracker(cfg); out = None
        for i in range(6):
            t = i*cfg['measurement_period']
            tr.ingest(perfect_pair(cfg, seq=i+1, t=t, rho=1.5, beta=.05, gap=cfg['pair_gap']), t+.3)
            out = tr.command(t+.3)
        self.assertEqual(tr.mode, 'TRACK')
        self.assertTrue(out[0] > 0 and all(type(x) is float for x in out))


class HornOffsetTests(unittest.TestCase):
    """Sensor (horn pivot) 13 cm ahead of the rear axle, measured 28 Nov."""
    L_OFF = .13

    def test_linear_model_matches_nonlinear_with_offset(self):
        from rover.model import relative_dynamics, linear_model
        v, d, h = .18, 1.4, 1e-6
        A, B, _, _ = linear_model(v, d, self.L_OFF); x0 = np.array([d, 0., 0.])
        Bn = np.column_stack([(relative_dynamics(x0, v+du[0], du[1], v, 0, self.L_OFF) -
                               relative_dynamics(x0, v-du[0], -du[1], v, 0, self.L_OFF))/(2*h)
                              for du in (np.array([h, 0.]), np.array([0., h]))])
        np.testing.assert_allclose(B, Bn, atol=1e-6)
        self.assertAlmostEqual(B[1, 1], -(1+self.L_OFF/d))
        np.testing.assert_array_equal(linear_model(v, d)[1], linear_model(v, d, 0.)[1])

    def test_transition_swings_the_pivot_when_yawing(self):
        from rover.model import cartesian_transition
        p = np.array([1., .2]); x = np.r_[p, 0., 0.]; P = np.eye(4)*.01; dth = .3
        new, _ = cartesian_transition(x, P, 1., 0., dth, 0., self.L_OFF)   # turn in place by 0.3 rad
        c, s = np.cos(dth), np.sin(dth); Rt = np.array([[c, s], [-s, c]])
        expect = Rt @ (p+[self.L_OFF, 0.])-[self.L_OFF, 0.]                # stationary target, pivot on a 13 cm arm
        np.testing.assert_allclose(new[:2], expect, atol=1e-12)
        new0, _ = cartesian_transition(x, P, 1., 0., dth, 0.)
        np.testing.assert_allclose(new0[:2], Rt @ p, atol=1e-12)

    def test_simulator_measures_from_the_pivot(self):
        from rover.simulation import geometry
        follower = np.array([0., 0., np.pi/2]); target = np.array([0., 1.13, 0.])
        rho, beta = geometry(follower, target, self.L_OFF)
        self.assertAlmostEqual(rho, 1.0); self.assertAlmostEqual(beta, 0.)
        self.assertEqual(geometry(follower, target), geometry(follower, target, 0.))

    def test_offset_widens_bearing_gain_and_legacy_law_fails_more(self):
        from rover.phase_e import approach_margins, approach_laws
        cfg = load_config(REPO/'Config/measured_config.json')
        no_off = dict(cfg, horn_offset_m=0.)
        leg = lambda c: approach_margins(c, *approach_laws(c)['legacy fixed'])['worst_bearing']['pm_deg']
        self.assertLess(leg(cfg), leg(no_off))
        self.assertTrue(approach_margins(cfg, *approach_laws(cfg)['LQR (lqi)'])['meets_spec'])


class FixedFollowerTests(unittest.TestCase):
    """Progress-report experiment 2: follower fixed, horn only."""

    def test_fixed_follower_tracks_with_zero_commands(self):
        from rover.controller import Tracker
        cfg = dict(load_config(REPO/'Config/measured_config.json'), mission='follow', desired_range=1.0, controller='lqi')
        free, fixed = Tracker(cfg), Tracker(dict(cfg, fixed_follower=True))
        for i in range(8):
            t = i*cfg['measurement_period']
            for tr in (free, fixed):
                tr.ingest(perfect_pair(cfg, seq=i+1, t=t, rho=1.5, beta=.2, gap=cfg['pair_gap']), t+.3)
                tr.command(t+.3)
        self.assertEqual(fixed.mode, 'TRACK')
        self.assertEqual(fixed.command(t+.35), (0., 0.))
        self.assertEqual(fixed.speed_est, 0.)
        self.assertGreater(free.speed_command, 0.)
        self.assertGreater(fixed.horn_command(t+.35), 5.)   # the horn still follows the target (+11 deg)


class Tier1bTests(unittest.TestCase):
    """29 Nov evening: direct + diffuse range law, range-dependent floor, stationary-target observer,
    pause-confirm-creep stop, odometry scale, O5 at another stand-off, range-scaled multipath."""

    def setUp(self):
        self.cfg = dict(load_config(REPO/'Config/measured_config.json'), mission='approach', desired_range=1.0,
                        controller='lqi', range_domain=[.45, 2.5])
        self.term = {'pause_band_m': .10, 'accept_band_m': .02, 'pairs': 3, 'settle_s': .3,
                     'creep_speed': .052, 'max_cycles': 3}

    def _rho(self, cfg, rho, beta=0.):
        m, why = estimate(perfect_pair(cfg, rho=rho, beta=beta, gap=cfg['pair_gap']), cfg)
        self.assertIsNotNone(m, why)
        return float(m.y[0])

    def test_diffuse_law_inverts_its_generator_and_reduces_to_the_power_law(self):
        cfg = dict(self.cfg, diffuse_amplitude=30.)
        for rho in (.6, 1., 1.75):
            self.assertAlmostEqual(self._rho(cfg, rho), rho, delta=1e-6*rho)        # e = 0: exact
            self.assertAlmostEqual(self._rho(cfg, rho, np.deg2rad(15)), rho, delta=.03*rho)
        for rho in (.8, 1.3):
            self.assertAlmostEqual(self._rho(dict(self.cfg, diffuse_amplitude=0.), rho), self._rho(self.cfg, rho), places=12)

    def test_diffuse_law_amplifies_amplitude_errors_by_one_over_n_eff(self):
        cfg = dict(self.cfg, diffuse_amplitude=30.); rho = 1.4; eps = 1e-4
        p = perfect_pair(cfg, rho=rho, beta=0., gap=cfg['pair_gap'])
        scaled = replace(p, amplitude_minus=p.amplitude_minus*(1+eps), amplitude_plus=p.amplitude_plus*(1+eps))
        slope = (np.log(estimate(scaled, cfg)[0].y[0])-np.log(estimate(p, cfg)[0].y[0]))/np.log(1+eps)
        total = p.amplitude_minus*p.amplitude_plus
        self.assertAlmostEqual(slope, -total/(total-30.**2), places=3)
        tiny = dict(cfg, diffuse_amplitude=.999*np.sqrt(total))
        self.assertEqual(estimate(p, tiny)[1], 'diffuse_dominated')

    def test_range_floor_scales_with_range(self):
        from rover.sensing import range_floor_rel
        self.assertEqual(range_floor_rel(1.7, self.cfg), self.cfg['range_noise_floor_rel'])
        cfg = dict(self.cfg, range_noise_floor_rel=.15, range_noise_floor_power=1.)
        self.assertAlmostEqual(range_floor_rel(.6, cfg), .09); self.assertAlmostEqual(range_floor_rel(1.75, cfg), .2625)

    def test_stationary_observer_keeps_zero_velocity_and_averages(self):
        from rover.observer import Observer
        cfg = dict(self.cfg, approach_stationary_target=True)
        sd = {}
        for kind, c in (('stationary', cfg), ('cv', self.cfg)):
            ob = Observer(c); rng = np.random.default_rng(1)
            for i in range(12):
                t = .5*i; ob.predict(t, 0., 0.)
                m, _ = estimate(perfect_pair(c, seq=i+1, t=t, rho=1.2+rng.normal(0, .05), beta=0., gap=c['pair_gap']), c)
                ob.correct(m)
            sd[kind] = float(np.sqrt(ob.covariance[0, 0]))
            if kind == 'stationary':
                self.assertTrue(np.all(ob.state[2:] == 0.) and np.all(ob.covariance[2:, :] == 0.))
        self.assertLess(sd['stationary'], .6*sd['cv'])

    def test_stationary_belief_survives_a_short_dropout_only(self):
        from rover.controller import Tracker
        cfg = dict(self.cfg, approach_stationary_target=True, stationary_hold_s=4.)
        tr = Tracker(cfg)
        for i in range(4):
            t = .5*i; tr.ingest(perfect_pair(cfg, seq=i+1, t=t, rho=1.5, beta=0., gap=cfg['pair_gap']), t+.3); tr.command(t+.3)
        t_last = tr.last_accepted
        tr.command(t_last+2.); self.assertEqual((tr.mode, tr.reason), ('HOLD', 'measurement_timeout'))
        self.assertTrue(tr.observer.initialized)
        tr.command(t_last+4.5); self.assertFalse(tr.observer.initialized)
        plain = Tracker(self.cfg)
        for i in range(4):
            t = .5*i; plain.ingest(perfect_pair(self.cfg, seq=i+1, t=t, rho=1.5, beta=0., gap=cfg['pair_gap']), t+.3); plain.command(t+.3)
        plain.command(plain.last_accepted+2.); self.assertFalse(plain.observer.initialized)

    def _terminal_run(self, rho_final):
        """Pairs at rho_final with the rover stopped: the first command pauses, fresh pairs at rest decide."""
        from rover.controller import Tracker
        cfg = dict(self.cfg, approach_stationary_target=True, terminal_confirm=self.term)
        tr = Tracker(cfg); out = []
        for i in range(10):
            t = .5*i
            tr.ingest(perfect_pair(cfg, seq=i+1, t=t, rho=rho_final, beta=0., gap=cfg['pair_gap']), t+.3)
            out.append((tr.command(t+.3), tr.mode, tr.reason, tr.terminal))
        return tr, out

    def test_pause_then_latch_within_the_accept_band(self):
        tr, out = self._terminal_run(1.01)
        reasons = [o[2] for o in out]
        self.assertIn('confirming_standoff', reasons)
        self.assertTrue(tr.stop_latched); self.assertEqual(tr.stop_reason, 'stationary_target_standoff')
        first_pause = reasons.index('confirming_standoff')
        self.assertGreaterEqual(reasons.index('stationary_target_standoff')-first_pause, 3)   # waited for fresh pairs
        self.assertTrue(all(o[0] == (0., 0.) for o in out[first_pause:]))

    def test_pause_then_creep_when_still_short_of_the_stand_off(self):
        tr, out = self._terminal_run(1.06)
        self.assertFalse(tr.stop_latched)
        creeping = [o for o in out if o[3] == 'creep' and o[0][0] > 0]
        self.assertTrue(creeping)
        self.assertTrue(all(tr.cfg['min_speed'] <= o[0][0] <= self.term['creep_speed'] for o in creeping))

    def test_blocked_governor_near_the_stand_off_pauses_instead_of_holding(self):
        from rover.controller import Tracker
        cfg = dict(self.cfg, approach_stationary_target=True, terminal_confirm=self.term, range_noise_floor_rel=.6)
        tr = Tracker(cfg)
        for i in range(4):
            t = .5*i; tr.ingest(perfect_pair(cfg, seq=i+1, t=t, rho=1.07, beta=0., gap=cfg['pair_gap']), t+.3)
            tr.command(t+.3)
        self.assertEqual((tr.mode, tr.reason), ('TRACK', 'confirming_standoff'))   # 3 sigma = 0.96 m: governor blocked
        far = Tracker(dict(cfg, terminal_confirm=None))
        for i in range(4):
            t = .5*i; far.ingest(perfect_pair(cfg, seq=i+1, t=t, rho=1.07, beta=0., gap=cfg['pair_gap']), t+.3)
            far.command(t+.3)
        self.assertEqual((far.mode, far.reason), ('HOLD', 'clearance_uncertain'))

    def test_odometry_scale_shortens_the_predicted_travel(self):
        from rover.controller import Tracker
        moved = {}
        for s in (1., .75):
            cfg = dict(self.cfg, approach_stationary_target=True, odometry_scale=s)
            tr = Tracker(cfg); tr.ingest(perfect_pair(cfg, seq=1, t=0., rho=1.5, beta=0., gap=cfg['pair_gap']), .3)
            tr.advance(.3); x0 = tr.observer.state[0]
            tr.speed_est = tr.speed_command = .1
            for k in range(1, 21):
                tr.advance(.3+.05*k)
            moved[s] = x0-tr.observer.state[0]
        self.assertAlmostEqual(moved[.75]/moved[1.], .75, places=6)

    def test_o5_envelope_moves_with_the_stand_off(self):
        from rover.phase_e import approach_envelope, largest_bearing_rate
        cfg = load_config(REPO/'Config/measured_config.json')
        self.assertEqual(approach_envelope(cfg, .9)[0][0], 1.0)
        self.assertAlmostEqual(approach_envelope(cfg, .9, standoff=.6)[0][0], .6)
        self.assertEqual(largest_bearing_rate(cfg), cfg['approach_design']['bearing_rate'])

    def test_terminal_confirm_is_validated(self):
        import json
        path = Path(tempfile.mkdtemp())/'c.json'
        raw = json.loads((REPO/'Config/measured_config.json').read_text(encoding='utf-8'))
        for bad in ({**self.term, 'accept_band_m': .2}, {**self.term, 'creep_speed': .01}, {'pairs': 3}):
            path.write_text(json.dumps(dict(raw, desired_range=1.0, terminal_confirm=bad)), encoding='utf-8')
            with self.assertRaises(ValueError):
                load_config(path)
        path.write_text(json.dumps(dict(raw, desired_range=1.0, terminal_confirm=self.term)), encoding='utf-8')
        load_config(path)

    def test_room_range_field_can_scale_with_range(self):
        from rover.simulation import MultipathModel, FRINGE_DEFAULTS
        f, tg = np.array([0., 0., 0.]), np.array([1.6, .3, 0.]); d = float(np.hypot(1.6, .3))
        only_range = dict(FRINGE_DEFAULTS, room_range_ln_sd=.08)
        g0 = MultipathModel(only_range, self.cfg, 5).gain(1, f, tg)
        g1 = MultipathModel(dict(only_range, room_range_scale_ref_m=1.), self.cfg, 5).gain(1, f, tg)
        self.assertAlmostEqual(np.log(g1), np.log(g0)*d, places=10)
        bearing_only = dict(FRINGE_DEFAULTS, fringe_ln_sd=.1, room_bearing_sd_deg=20.)
        self.assertEqual(MultipathModel(bearing_only, self.cfg, 5).gain(1, f, tg),
                         MultipathModel(dict(bearing_only, room_range_scale_ref_m=1.), self.cfg, 5).gain(1, f, tg))



class PursuitFeedforwardTests(unittest.TestCase):
    """LOS / pursuit feedforward, integral hold and target profiles (2 Dec 2026)."""
    def setUp(self):
        self.cfg = dict(load_config(), controller='lqi', mission='follow', pursuit_feedforward=True)

    def _tracking(self, cfg):
        tr = Tracker(cfg)
        d = cfg['desired_range']
        for i in range(6):
            t = i*cfg['measurement_period']
            tr.ingest(perfect_pair(cfg, seq=i+1, t=t, rho=d, beta=0., gap=cfg['pair_gap']), t+.1)
            tr.command(t+.1)
        self.assertEqual(tr.mode, 'TRACK')
        return tr, t+.1

    def _set(self, tr, x):
        tr.observer.nodes[-1].x = np.array(x, float); tr.integral = 0.; tr.ff_state = None

    def test_speed_feedforward_matches_target_speed_on_the_setpoint(self):
        tr, now = self._tracking(self.cfg)
        d = self.cfg['desired_range']
        for vt in (.10, .15):
            self._set(tr, [d, 0., vt, 0.])
            speed, steer = tr.command(now)
            self.assertAlmostEqual(speed, vt, places=6)
            self.assertAlmostEqual(steer, 0., places=6)

    def test_los_rate_feedforward_steers_with_lateral_target_motion(self):
        tr, now = self._tracking(self.cfg)
        d = self.cfg['desired_range']
        for vy, sign in ((.05, 1), (-.05, -1)):
            self._set(tr, [d, 0., .12, vy])
            _, steer = tr.command(now)
            self.assertEqual(np.sign(steer), sign)

    def test_feedforward_lowpass_starts_at_the_first_value_and_lags_changes(self):
        cfg = dict(self.cfg, feedforward_tau_s=3.)
        tr, now = self._tracking(cfg)
        d = cfg['desired_range']
        self._set(tr, [d, 0., .10, 0.]); self.assertAlmostEqual(tr.command(now)[0], .10, places=6)
        tr.observer.nodes[-1].x = np.array([d, 0., .15, 0.]); tr.integral = 0.
        self.assertLess(tr.command(now)[0], .11)

    def test_default_is_the_original_law(self):
        cfg = dict(self.cfg, pursuit_feedforward=False)
        tr, now = self._tracking(cfg)
        d = cfg['desired_range']
        self._set(tr, [d, 0., .05, 0.])
        self.assertAlmostEqual(tr.command(now)[0], cfg['nominal_speed'], places=6)

    def test_integral_hold_survives_hold_but_not_stop(self):
        for policy, expect in (('reset', 0.), ('hold', .2)):
            tr = Tracker(dict(self.cfg, integral_on_stop=policy)); tr.integral = .2
            tr._stop('HOLD', 'measurement_timeout'); self.assertEqual(tr.integral, expect)
            tr._stop('STOP', 'near_target_latched'); self.assertEqual(tr.integral, 0.)

    def test_profile_scenario_stops_the_target(self):
        _, rows = run_simulation(self.cfg, {'profile': [[0, .1, 0], [10, 0., 0]]}, 1)
        x = {round(r[0], 2): r[11] for r in rows}
        self.assertAlmostEqual(x[20.0], x[12.0], places=9)
        self.assertGreater(x[9.0]-x[1.0], .7)

    def test_study_marks_scenarios_beyond_top_speed_infeasible(self):
        from rover.study import scenarios, feasible
        cfg = load_config(REPO/'Config/measured_config_motor.json')
        self.assertTrue(feasible(scenarios(.10)['speed_step_up'], cfg))
        self.assertFalse(feasible(scenarios(.18)['speed_step_up'], cfg))
        self.assertFalse(feasible(scenarios(.18)['actuator_mismatch'], cfg))


if __name__=='__main__':unittest.main()
