const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');

const file = require('node:path').join(__dirname, '..', '3v3_gazebo_demo', '1v1_gazebo', 'jes_match.html');
const script = fs.readFileSync(file, 'utf8').match(/<script>([\s\S]*?)<\/script>/)[1];

function harness() {
  let time = 1000;
  const calls = [];
  const elements = new Map();
  const failures = new Map();
  const states = {
    13: { phase: 'IDLE', ready: true, navigation_available: true, navigation_jes_trial: true,
      odom_fresh: true, guard_fresh: true, action_id: 0 },
    17: { phase: 'IDLE', ready: true, navigation_available: true, navigation_jes_trial: true,
      odom_fresh: true, guard_fresh: true, action_id: 0 }
  };
  const response = (data, status=200) => ({ status, ok: status===200,
    headers: new Headers({ 'Content-Type': 'application/json' }), json: async()=>data });
  const element = id => {
    if (!elements.has(id)) elements.set(id,{
      getBoundingClientRect:()=>({width:0,height:0}),
      getContext:()=>({setTransform(){},clearRect(){}}),
      prepend(){}, checked:false
    });
    return elements.get(id);
  };
  const context = vm.createContext({
    performance: { now:()=>time }, setTimeout(){}, AbortSignal, Headers, URLSearchParams,
    crypto, structuredClone, document:{ getElementById:element, hasFocus:()=>true,
      hidden:false, addEventListener(){}, createElement:()=>({}) }, window:{addEventListener(){}},
    fetch: async (url,options) => {
      if (url==='/api/jes/course') return new Promise(()=>{});
      const body = url.includes('a1') || options.headers['X-R550-Vehicle']==='a1'?13:17;
      const op = url.split('/').at(-1);
      calls.push({url,body,op,options});
      const fail = failures.get(body+':'+op);
      if (fail) return response({error:'未收到车辆响应'},fail);
      if (op==='stop') { states[body].phase='IDLE'; return response({ok:true}); }
      if (url==='/api/navigation/start' || url==='/api/jes/start') {
        Object.assign(states[body],{phase:'MOVING',ready:false});
        return response({action_id:++states[body].action_id});
      }
      return response(structuredClone(states[body]));
    }
  });
  const run = text => vm.runInContext(text,context);
  run(script);
  run(`
    config = {bounds:[[0,0],[4.38,3.72]],cars:{
      13:{start:[.88,.45],lane:[[.22,.22],[1.78,3.5]],heading:0,checkpoints:[]},
      17:{start:[3.5,.45],lane:[[2.60,.22],[4.16,3.5]],heading:0,checkpoints:[]}
    }};
    fleet = new Map([[13,{id:'a1',connected:true,token:'a-token'}],
                     [17,{id:'b1',connected:true,token:'b-token'}]]);
    poses = {13:[2.9,1.3,1],17:[3.2,1.6,1]};
    frameAt = performance.now();
    el('supervised').checked = true;
    render();
  `);
  const advance = ticks => { time+=ticks; run('frameAt=performance.now()'); };
  const poll = async body => { await run('pollCar('+body+')'); await new Promise(setImmediate); };
  return {run,advance,poll,calls,states,failures};
}

async function positioningTest() {
  const h=harness();
  const {run,poll,advance,calls,states}=h;
  assert.equal(run("el('begin').disabled"),true);
  assert.equal(run("el('position').disabled"),false);
  run("el('position').onclick()");
  await poll(13);
  await poll(17);
  assert.equal(run('phase'),'positioning');
  const starts=()=>calls.filter(call=>call.url==='/api/navigation/start');
  const complete=(body,code)=>{
    Object.assign(states[body],{phase:'IDLE',ready:true,navigation:{phase:'reached'}});
    run(code);
  };
  assert.equal(starts().length,1);
  assert.equal(starts()[0].body,13);
  assert.deepEqual(JSON.parse(starts()[0].options.body),{target:[.88,.45],heading_deg:90,speed:.2,supervised:true});
  await poll(17);
  assert.equal(starts().length,1);
  complete(13,'poses[13]=[.88,.45,Math.PI/2]');
  advance(130);
  await poll(13);
  advance(550);
  await poll(13);
  await poll(17);
  assert.equal(starts().length,2);
  assert.equal(starts()[1].body,17);
  assert.deepEqual(JSON.parse(starts()[1].options.body),{target:[3.5,.45],heading_deg:90,speed:.2,supervised:true});
  complete(17,'poses[17]=[3.5,.45,Math.PI/2]');
  advance(130);
  await poll(17);
  advance(550);
  await poll(13);
  await poll(17);
  assert.equal(run('phase'),'idle');
  assert.equal(run('startProblem()'),'');
  assert.equal(calls.some(call=>call.url==='/api/jes/start'),false);
  assert.equal(run("el('supervised').checked"),false);
}

async function recoveryTest() {
  const {run,poll,advance,calls,states,failures}=harness();
  run(`
    poses={13:[.88,.45,Math.PI/2],17:[3.5,.45,Math.PI/2]};
    armFrom(fleet);
    phase='moving'; completed=1; scores[13]=2; attacker=17;
    round={sentAt:performance.now(),moves:{
      13:{target:[.68,.8],actionId:8,order:[0],acceptedAt:performance.now()},
      17:{target:[3.7,.8],actionId:9,order:[0],acceptedAt:performance.now()}
    }};
    pendingProposal={pair:{frame:45,proposal:{zone:2,zone_name:'Z3'}},moves:{
      13:{target:[.68,2.28],order:[2],role:'defender'},
      17:{target:[3.7,2.28],order:[2],role:'attacker'}
    }};
  `);
  Object.assign(states[13],{phase:'MOVING',action_id:8,moving:true});
  Object.assign(states[17],{phase:'MOVING',action_id:9,moving:true});
  advance(500);
  failures.set('17:jes-lease',503);
  await poll(17);
  await poll(13);
  assert.equal(run('phase'),'moving');
  assert.equal(calls.filter(call=>call.op==='stop').length,0);
  assert.equal(run('linkFailures.has(17)'),true);
  failures.delete('17:jes-lease');
  advance(80);
  await poll(17);
  assert.equal(run('linkFailures.size'),0);
  assert.equal(run('phase'),'moving');
  advance(810);
  failures.set('17:jes-lease',503);
  failures.set('17:stop',503);
  await poll(17);
  assert.equal(run('phase'),'stopping');
  Object.assign(states[13],{moving:false});
  Object.assign(states[17],{moving:false});
  await poll(13);
  await poll(17);
  assert.equal(run('phase'),'stopping');
  failures.delete('17:stop');
  failures.delete('17:jes-lease');
  run("fleet.get(17).token='reconnected'");
  await poll(17);
  assert.equal(run('phase'),'paused');
  assert.equal(run('scores[13]'),2);
  assert.equal(run("el('resume').disabled"),true);
  await poll(13);
  await poll(17);
  assert.equal(run("el('resume').disabled"),false);
  run("el('resume').onclick()");
  assert.equal(run('phase'),'arming');
  assert.equal(run('completed'),1);
  assert.equal(run('attacker'),17);
  assert.equal(run('matchCars.get(17).token'),'reconnected');
  assert.equal(run('round'),null);
  await poll(13);
  await poll(17);
  const starts=calls.filter(call=>call.url==='/api/jes/start').map(call=>JSON.parse(call.options.body));
  assert.equal(starts.length,2);
  assert.deepEqual(starts.map(start=>start.checkpoint),[2,2]);
  assert.deepEqual(starts.map(start=>start.role),['defender','attacker']);
  assert.equal(starts[0].round_id,starts[1].round_id);
}

async function boundaryRecoveryTest() {
  const {run,poll,advance,calls,states}=harness();
  run(`
    armFrom(fleet);
    phase='moving'; completed=2; scores[13]=3; scores[17]=3;
    poses={13:[1.790,1.794,.20],17:[3.50,.45,Math.PI/2]};
    pendingProposal={pair:{frame:45,proposal:{zone:2,zone_name:'Z3'}},moves:{
      13:{target:[.68,2.28],order:[2],role:'attacker'},
      17:{target:[3.7,2.28],order:[2],role:'defender'}
    }};
    checkActiveField();
  `);
  assert.equal(run('phase'),'stopping');
  await poll(13);
  await poll(17);
  assert.equal(run('phase'),'paused');
  await poll(13);
  await poll(17);
  assert.equal(run("el('resume').disabled"),true);
  assert.equal(run("el('position').disabled"),false);
  run("el('position').onclick()");
  await poll(13);
  await poll(17);
  assert.equal(calls.filter(call=>call.url==='/api/navigation/start').length,1);
  Object.assign(states[13],{phase:'IDLE',ready:true,navigation:{phase:'reached'}});
  run('poses[13]=[.88,.45,Math.PI/2]');
  advance(130);
  await poll(13);
  advance(550);
  await poll(13);
  await poll(17);
  assert.equal(run('phase'),'paused');
  assert.equal(run('completed'),2);
  assert.equal(run('scores[13]'),3);
  assert.equal(run('pendingProposal.pair.proposal.zone'),2);
  assert.equal(calls.filter(call=>call.url==='/api/jes/start').length,0);
}

(async()=>{
  await positioningTest();
  await recoveryTest();
  await boundaryRecoveryTest();
  console.log('Sequential positioning, transient miss, stop retry, original targets and boundary recovery passed.');
})().catch(error=>{console.error(error);process.exitCode=1;});
