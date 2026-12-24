import assert from "node:assert/strict";
import fs from "node:fs/promises";
const source=await fs.readFile(new URL("../serial.js",import.meta.url),"utf8");
const {SpikeSerialConnection}=await import("data:text/javascript;base64,"+Buffer.from(source).toString("base64"));
let reads=0, locks=0, closed=0, error=0, disconnected=0, text="";
const port={getInfo:()=>({}),open:async opts=>assert.equal(opts.bufferSize,65536),
close:async()=>{closed++;},
get readable(){return {getReader(){return {async read(){
  switch(++reads){
    case 1: return {value:new TextEncoder().encode("first\n"),done:false};
    case 2: throw Error("recoverable");
    case 3: return {value:new TextEncoder().encode("second\n"),done:false};
    default: return {done:true};
  }
},releaseLock(){locks++}};}};}};
const c=new SpikeSerialConnection(port,{onData:s=>text+=s,onError:()=>error++,onDisconnect:()=>disconnected++});
await c.open();await c.readTask;
assert.equal(text,"first\nsecond\n");assert.equal(error,1);assert.equal(locks,2);assert.equal(closed,1);assert.equal(disconnected,1);
console.log("WebSerial transient read recovery + fatal cleanup PASS");
