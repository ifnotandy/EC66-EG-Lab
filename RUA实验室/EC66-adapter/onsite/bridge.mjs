// ORA's Pi extension owns tool registration and dispatch; the host owns simulation.
import {pathToFileURL} from 'node:url';
import {createInterface} from 'node:readline';
const {createPiRuntime,runTurn}=await import(pathToFileURL(process.argv[2]).href);
const lines=createInterface({input:process.stdin,terminal:false})[Symbol.asyncIterator]();
const read=async()=>{const line=await lines.next(); if(line.done)throw Error('unexpected EOF');return JSON.parse(line.value)};
const send=x=>process.stdout.write(JSON.stringify(x)+'\n');
const names=['grasp','lift','replace','finish','abort'];
const definitions=names.map(name=>({type:'function',function:{name,description:name+' in simulation only',parameters:{type:'object'}}}));
let input,reply,receipt,turnNo=0;
const core={
  config:{policy:{model:'ec66-policy',context_window_tokens:8192,max_output_tokens:512},
    tools:{definitions},provider:{}},
  systemText:'Simulated EC66. One bounded tool per observation.',playState:null,
  turn:{},closed:false,
  prepareRequest:async()=>[{role:'user',content:JSON.stringify(input.observation)}],
  async exchange(){
    if(reply) throw Error('duplicate provider invocation');
    const {tool,object}=input.action;
    if(!names.includes(tool))throw Error('unexpected tool');
    reply={id:'sim-'+(++turnNo),type:'function',function:{name:tool,arguments:JSON.stringify({object})}};
    return {assistant:{content:null},calls:[reply],outputRejection:null,finishReason:'tool_calls',modelCallId:reply.id};
  },
  beforeTool:async id=>({block:id!==reply.id || Boolean(receipt),terminate:true}),
  async executeTool(id){
    if(id!==reply.id||receipt)throw Error('unexpected call');
    send({type:'invoke',id,tool:reply.function.name,...JSON.parse(reply.function.arguments)});
    receipt=await read();
    return {terminate:true,text:JSON.stringify(receipt),details:receipt};
  },
  endOfReply:()=>({continueTurn:false}),
  operatorAbort(){throw Error('aborted')}
};
const runtime=await createPiRuntime(core,{agentDir:process.cwd(),sessionDir:null});
send({type:'ready'});
while(true){
  input=await read();
  if(input.quit)break;
  reply=receipt=null;
  await runTurn(runtime.session,core,JSON.stringify(input.observation),{step:turnNo});
  if(core.turn.fatal)throw core.turn.fatal;
  if(!receipt)throw Error('no Pi tool receipt');
  send({type:'settled',id:reply.id});
}
await runtime.dispose?.();
process.exit(0);
