const assert = require('node:assert/strict');
const P = require('./physics.js');
for (const name of Object.keys(P.scenarios)) {
  const route = P.geometry(name);
  const base = P.simulate(P.defaults, route, null, false);
  const identical = P.simulate(P.defaults, route, base.commands, false);
  assert.deepEqual(identical.arr, base.arr, name+' identical fixed-input replay');
  for (const setup of [P.defaults, {...P.defaults,arbF:225,arbR:45}, {...P.defaults,arbF:45,arbR:225}]) {
    for (const adaptive of [false,true]) {
      const run = P.simulate(setup, route, adaptive?null:base.commands, adaptive);
      assert.equal(run.arr.length,base.arr.length);
      for (const q of run.arr) {
        for (const k of ['x','y','u','v','h','w','speed','station','offset','ax','ay']) assert(Number.isFinite(q[k]),name+' '+k);
        for (const tyre of q.tires) {
          assert(tyre.load>0 && tyre.use>=0 && tyre.use<=100);
          for (const k of ['load','fy','fx','slip','travel','patch']) assert(Number.isFinite(tyre[k]),name+' tyre '+k);
        }
        if(name==='braking') assert.equal(q.balance,null);
        else if(q.balance) assert(Number.isFinite(q.balance.value));
      }
    }
  }
  console.log('PASS',name);
}
const medium=P.geometry('medium');
const baseline=P.simulate(P.defaults,medium,null,false);
const front=P.simulate({...P.defaults,arbF:225,arbR:45},medium,baseline.commands,false);
const rear=P.simulate({...P.defaults,arbF:45,arbR:225},medium,baseline.commands,false);
const apex=P.atStation(baseline,medium.apex);
const f=P.atTime(front,apex.time),r=P.atTime(rear,apex.time);
assert(f.balance.value>apex.balance.value && r.balance.value<apex.balance.value,'ARB balance at medium corner apex');
assert(P.transferShare(f)>P.transferShare(r),'ARB load transfer distribution');
const bumps=P.geometry('bumps'),b=P.simulate(P.defaults,bumps,null,false);
assert(b.arr.some(q=>q.tires.some(t=>Math.abs(t.travel)>.001)),'bump suspension response');
console.log('PASS ARB apex trend and bump response');
