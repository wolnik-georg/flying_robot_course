import json,sys,math
a=json.load(open(sys.argv[1])); b=json.load(open(sys.argv[2]))
ra=a['rounds'][0]; rb=b['rounds'][0]; n=0; mx=0.0; bad=[]
def walk(x,y,p=''):
    global n,mx
    if isinstance(x,dict):
        for k in x:
            if k.startswith('seconds'): continue
            if k not in y: bad.append(p+k+' missing'); continue
            walk(x[k],y[k],p+k+'.')
    elif isinstance(x,list):
        if len(x)!=len(y): bad.append(p+' len'); return
        for i,(u,v) in enumerate(zip(x,y)): walk(u,v,p+str(i)+'.')
    elif isinstance(x,(int,float)) and not isinstance(x,bool):
        n+=1
        if isinstance(y,(int,float)):
            d=abs(x-y) if not(math.isnan(x) and math.isnan(y)) else 0.0
            mx=max(mx,d)
        else: bad.append(p+' type')
    else:
        n+=1
        if x!=y: bad.append(p+' '+str(x)[:30]+' vs '+str(y)[:30])
walk(ra,rb); print(sys.argv[2].split('/')[-1],'fields',n,'max abs diff',mx,'non-numeric/struct mismatches',bad[:5])
