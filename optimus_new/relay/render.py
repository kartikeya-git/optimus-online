"""Render a local GLB with the project Crucible server and system Chrome."""
import base64,json,subprocess,sys
from .source import OUT
def run(names):
    folder=OUT/'preview'
    p=subprocess.Popen(['node','node_modules/@codepawlhq/crucible/bin/crucible-mcp.mjs','--backend','cpu','--assets',str(folder)],stdin=-1,stdout=-1,text=True)
    counter=0
    def rpc(method,params,reply=True):
        nonlocal counter
        d=dict(jsonrpc='2.0',method=method,params=params)
        counter+=1
        if reply:d['id']=counter
        print(json.dumps(d),file=p.stdin,flush=True)
        if reply:
            for line in p.stdout:
                r=json.loads(line)
                if r.get('id')==counter:
                    if 'error' in r or r['result'].get('isError'):raise RuntimeError(str(r)[:800])
                    return r['result']
            raise RuntimeError('Crucible exited')
    def call(name,**kw):
        return rpc('tools/call',dict(name=name,arguments=kw))
    try:
        rpc('initialize',dict(protocolVersion='2025-06-18',capabilities={},clientInfo=dict(name='base-check',version='1')))
        rpc('notifications/initialized',{},False)
        for name in names:
            res=call('scene_create_asset',recipe=dict(schemaVersion=1,format='crucible.asset',assetName=name+'.glb'))
            print(name,str(res)[:220])
            result=call('scene_look',width=1024,height=1024)
            image=next(v for v in result['content'] if v['type']=='image')
            assert image['mimeType']=='image/png'
            (folder/(name+'.png')).write_bytes(base64.b64decode(image['data']))
    finally:
        p.stdin.close()
        p.wait(timeout=30)
if __name__=='__main__':
    run(sys.argv[1:] or ["robot","truck","robot_front","robot_back","truck_side","robot_ref","truck_ref"])
