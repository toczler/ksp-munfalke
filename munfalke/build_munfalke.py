"""Generate Munfalke 1 from installed part definitions and stock part snapshots.

The vehicle layout, connections, fuel allocation and staging are new. Individual
part snapshots are reused from the game's stock craft, not the downloaded lander.
"""
from __future__ import annotations

import copy
import json
import math
import os
import re
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# Default Steam location on Windows; override with --ksp or the KSP_DIR variable.
KSP = Path(os.environ.get("KSP_DIR", r"C:\Program Files (x86)\Steam\steamapps\common\Kerbal Space Program"))


@dataclass
class Node:
    name: str
    values: list = field(default_factory=list)
    children: list = field(default_factory=list)

    def get(self, key, default=None):
        return next((v for k, v in self.values if k == key), default)

    def set(self, key, value):
        self.values = [(k, v) for k, v in self.values if k != key]
        self.values.append((key, str(value)))

    def nodes(self, name):
        return [n for n in self.children if n.name == name]

    def render(self, depth=0):
        indent = '\t' * depth
        lines = [] if self.name == 'ROOT' else [indent + self.name, indent + '{']
        d = depth if self.name == 'ROOT' else depth + 1
        lines += ['\t' * d + k + ' = ' + v for k, v in self.values]
        for child in self.children:
            lines.extend(child.render(d))
        if self.name != 'ROOT':
            lines.append(indent + '}')
        return lines


def parse(text):
    root = Node('ROOT')
    stack = [root]
    pending = None
    for line in text.splitlines():
        line = line.split('//', 1)[0].strip()
        for token in re.split(r'([{}])', line):
            token = token.strip()
            if not token:
                continue
            if token == '{':
                if pending is None:
                    raise ValueError('Unnamed node')
                n = Node(pending)
                stack[-1].children.append(n)
                stack.append(n)
                pending = None
            elif token == '}':
                stack.pop()
            elif '=' in token:
                k, v = token.split('=', 1)
                stack[-1].values.append((k.strip(), v.strip()))
            else:
                pending = token
    if len(stack) != 1:
        raise ValueError('Unbalanced braces')
    return root


def vector(text):
    return tuple(float(v.strip()) for v in text.split(',')[:3])


def fmt(v):
    return ','.join(f'{x:.9g}' for x in v)


def qmul(a, b):
    x,y,z,w = a
    X,Y,Z,W = b
    return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)


def rotate(q, v):
    return qmul(qmul(q, (*v, 0)), (-q[0],-q[1],-q[2],q[3]))[:3]


def main(ksp_dir=None):
    ksp = Path(ksp_dir) if ksp_dir else KSP
    configs = {}
    for folder in ['Squad', 'MechJeb2']:
        for path in (ksp / 'GameData' / folder).rglob('*.cfg'):
            try:
                tree = parse(path.read_text(encoding='utf-8-sig', errors='replace'))
            except (ValueError, IndexError):
                continue
            for node in tree.nodes('PART'):
                if node.get('name'):
                    configs[node.get('name').replace('_', '.')] = node

    templates = {}
    # Only bundled stock craft supply saved part states; no downloaded designs.
    for filename in ['Kerbal X.craft', 'ToTheMun.craft', 'AeroEquus.craft',
                     'GDLV3.craft', 'ComSat Lx.craft', 'Science Jr.craft']:
        for n in parse((ksp/'Ships/VAB'/filename).read_text(encoding='utf-8-sig', errors='replace')).nodes('PART'):
            key = n.get('part').rsplit('_', 1)[0]
            templates.setdefault(key, n)

    parts = []
    info = []
    identity = (0, 0, 0, 1)

    def add(key, pos, stage=-1, group='lander', quat=identity):
        cfg = configs[key]
        template = templates.get(key)
        n = Node('PART')
        if template:
            n.children = copy.deepcopy(template.children)
            n.children = [c for c in n.children if c.name in ('MODULE','RESOURCE','EVENTS','ACTIONS','PARTDATA')]
            n.children = [c for c in n.children if c.get('name') != 'MechJebCore']
            cfgmods = {m.get('name') for m in cfg.nodes('MODULE')}
            n.children = [c for c in n.children if c.name != 'MODULE' or c.get('name') in cfgmods]
        else:
            n.children = [Node('EVENTS'), Node('ACTIONS')]
            for module in cfg.nodes('MODULE'):
                n.children.append(Node('MODULE', [('name', module.get('name')), ('isEnabled','True')]))
            n.children += copy.deepcopy(cfg.nodes('RESOURCE'))
        # Older bundled craft omit newer modules such as the Terrier variants.
        saved_modules = {m.get('name') for m in n.nodes('MODULE')}
        for module in cfg.nodes('MODULE'):
            if module.get('name') not in saved_modules:
                n.children.append(Node('MODULE', [('name', module.get('name')), ('isEnabled','True')]))
        ident = 2609250000 + len(parts)
        attrs = dict(part=f'{key}_{ident}', partName='Part', persistentId=ident,
                     pos=fmt(pos), attPos='0,0,0', attPos0=fmt(pos), rot=fmt(quat),
                     attRot=fmt(quat), attRot0=fmt(quat), mir='1,1,1', symMethod='Radial',
                     autostrutMode='Grandparent', rigidAttachment='False', istg=stage,
                     resPri=0, dstg=max(stage,0), sidx=-1, sqor=-1, sepI=-1,
                     attm=0, sameVesselCollision='False', modCost=0, modMass=0, modSize='0,0,0')
        for k,v in attrs.items(): n.set(k,v)
        # Reset saved action bindings, IDs, fuel depletion, and active state.
        def reset(node):
            for k,v in list(node.values):
                if k == 'actionGroup': node.set(k, 'None')
                if k == 'flagURL': node.set(k, 'Squad/Flags/default')
                if k == 'persistentId': node.set(k, '0')
            for child in node.children: reset(child)
        for child in n.children: reset(child)
        for module in n.nodes('MODULE'):
            name = module.get('name')
            if name in ('ModuleEngines','ModuleEnginesFX'):
                for k,v in dict(EngineIgnited='False', engineShutdown='False',
                                stagingEnabled='True', thrustPercentage=100).items(): module.set(k,v)
            if name == 'ModuleAnchoredDecoupler':
                module.set('isDecoupled', 'False')
                module.set('stagingEnabled', 'True')
                module.set('ejectionForcePercent', 100)
            if name == 'ModuleDecouple':
                module.set('isDecoupled','False')
                module.set('stagingEnabled', 'False' if key == 'HeatShield1' else 'True')
            if name == 'ModuleParachute':
                module.set('deploymentState','STOWED')
                module.set('stagingEnabled','True')
                module.set('deployAltitude',1000)
                module.set('minAirPressureToOpen',0.04)
            if name == 'ModulePartVariants':
                variant_cfg = next(m for m in cfg.nodes('MODULE') if m.get('name') == name)
                variants = variant_cfg.nodes('VARIANT')
                variant = variant_cfg.get('baseVariant', variants[0].get('name') if variants else '')
                if key == 'engineLargeSkipper.v2': variant = 'Shroud'
                module.set('selectedVariant', variant)
            if name == 'ModuleWheelDeployment':
                module.set('position',0)
                module.set('stateString','Retracted')
                module.set('deployTarget',0)
                for action in module.nodes('ACTIONS'):
                    for a in action.children:
                        if a.name in ('ActionToggle','ToggleAction'):
                            a.set('actionGroup','Gear')
        resource_cfg = {r.get('name'):r for r in cfg.nodes('RESOURCE')}
        for resource in n.nodes('RESOURCE'):
            if resource.get('name') in resource_cfg:
                rc = resource_cfg[resource.get('name')]
                resource.set('amount',rc.get('amount'))
                resource.set('maxAmount',rc.get('maxAmount'))
        parts.append(n)
        info.append(dict(key=key, cfg=cfg, pos=pos, quat=quat, group=group, parent=None))
        return len(parts)-1

    def nodepos(i, name):
        cfg = info[i]['cfg']
        raw = cfg.get('node_stack_'+name)
        for module in cfg.nodes('MODULE'):
            if module.get('name') == 'ModulePartVariants':
                for variant in module.nodes('VARIANT'):
                    if variant.get('name') == module.get('baseVariant'):
                        for nodes in variant.nodes('NODES'):
                            raw = nodes.get('node_stack_'+name, raw)
        if raw is None: raise ValueError(f'Missing {name} on {info[i]["key"]}')
        scale = float(cfg.get('rescaleFactor',1))
        return tuple(x*scale for x in vector(raw))

    def connect(parent, child, pnode=None, cnode=None):
        p,c = parts[parent],parts[child]
        p.values.append(('link',c.get('part')))
        info[child]['parent']=parent
        delta=tuple(a-b for a,b in zip(info[child]['pos'],info[parent]['pos']))
        c.set('attPos',fmt(delta))
        c.set('attPos0',fmt(delta))
        if pnode:
            p.values.append(('attN',pnode+','+c.get('part')))
            c.values.append(('attN',cnode+','+p.get('part')))
        else:
            c.set('attm',1)
            c.values.append(('srfN','srfAttach,'+p.get('part')))

    def stack(parent,key,stage=-1,group='lander',up=False, pnode=None):
        pnode = pnode or ('top' if up else 'bottom')
        cnode = 'bottom' if up else 'top'
        cfg = configs[key]
        if cfg.get('node_stack_'+cnode) is None:
            cnode = next(k.removeprefix('node_stack_') for k,v in cfg.values
                         if k.startswith('node_stack_'+cnode))
        childlocal = vector(cfg.get('node_stack_'+cnode))
        scale = float(cfg.get('rescaleFactor',1))
        childlocal=tuple(v*scale for v in childlocal)
        p = info[parent]['pos']
        attachment = nodepos(parent,pnode)
        pos = tuple(a+b-c for a,b,c in zip(p,attachment,childlocal))
        i=add(key,pos,stage,group)
        connect(parent,i,pnode,cnode)
        return i

    def radial(parent,key,offset,quat=identity,stage=-1,group='lander'):
        p=info[parent]['pos']
        i=add(key,tuple(a+b for a,b in zip(p,offset)),stage,group,quat)
        connect(parent,i)
        return i

    # New three-liquid-stage design; no rendezvous or fuel lines required.
    pod=add('mk1pod.v2',(0,28,0),group='capsule')
    stack(pod,'parachuteSingle',0,'capsule',up=True)
    shield=stack(pod,'HeatShield1',group='capsule')
    sep=stack(shield,'Decoupler.1',1,pnode='bottom')
    upper=stack(sep,'fuelTankSmall')
    lander=stack(upper,'fuelTank')
    engine=stack(lander,'liquidEngine3.v2',2)
    t_sep=stack(engine,'Decoupler.1',2,'transfer')
    transfer=stack(t_sep,'fuelTank.long',group='transfer')
    t_engine=stack(transfer,'liquidEngine3.v2',3,'transfer')
    core_sep=stack(t_engine,'Decoupler.1',3,'core')
    adapter=stack(core_sep,'largeAdapter',group='core')
    core1=stack(adapter,'Rockomax32.BW',group='core')
    core2=stack(core1,'Rockomax32.BW',group='core')
    core_engine=stack(core2,'engineLargeSkipper.v2',5,'core')

    # LT-2 orientation follows the stock landing leg's designed attachment angle.
    leg_quat=(-0.30070594,0,0,0.953716934)
    for angle in (45,135,225,315):
        a=math.radians(angle)
        yaw=(0,math.sin(a/2),0,math.cos(a/2))
        radial(lander,'landingLeg1-2',(0.85*math.sin(a),-1.08,0.85*math.cos(a)),qmul(yaw,leg_quat))
    for sign in (-1,1):
        radial(upper,'solarPanels5',(sign*0.626,0.1,0),(0,sign*math.sqrt(.5),0,math.sqrt(.5)))
        radial(upper,'batteryPack',(0,0.0,sign*0.626),(0,1,0,0) if sign<0 else identity)
    # AR202 stays with the lander. A pilot remains in control of the return capsule.
    radial(upper,'mumech.MJ2.AR202',(0,0.36,0.64),(0,-math.sqrt(.5),0,math.sqrt(.5)))
    radial(pod,'longAntenna',(.47,0.0,0),(0,math.sqrt(.5),0,math.sqrt(.5)),group='capsule')

    # Two symmetric solid boosters, no crossfeed; fins provide passive stability.
    for sign in (-1,1):
        # Original geometry; separation is delayed by the flight controller.
        dec=radial(core2,'radialDecoupler',(sign*1.25,1.0,0),
                   identity if sign<0 else (0,1,0,0),4,'booster')
        booster=radial(dec,'solidBooster1-1',(sign*.84,.7,0),
                       (0,sign*math.sqrt(.5),0,math.sqrt(.5)),5,'booster')
        stack(booster,'noseCone',group='booster',up=True)
        # Symmetric pair: outward thrust, opposing sideways components.
        # Exhaust points sideways away from the central tanks.
        for side in (-1, 1):
            a = sign * side * math.pi / 4
            yaw = (0, math.sin(a/2), 0, math.cos(a/2))
            roll = (0, 0, -sign*math.sqrt(.5), math.sqrt(.5))
            quat = qmul(yaw, roll)
            if side < 0:
                quat = qmul(quat, (0, 1, 0, 0))
            radial(booster, 'sepMotor1', (sign*.44, 0, side*.44),
                   quat, 4, 'booster')
    for angle in (45,135,225,315):
        a=math.radians(angle)
        # Stock AV-R8 extends toward -X with the identity orientation.
        yaw=(0,math.sin(a/2),0,math.cos(a/2))
        radial(core2,'R8winglet',(-1.65*math.cos(a),-1.1,1.65*math.sin(a)),yaw,group='core')

    # Place the engine bells above the VAB floor.
    bottom=min(info[core_engine]['pos'][1]-1.362,
               *(x['pos'][1]-3.914617 for x in info if x['key']=='solidBooster1-1'))
    shift=1.5-bottom
    for i,n in enumerate(parts):
        p=info[i]['pos']; p=(p[0],p[1]+shift,p[2]); info[i]['pos']=p; n.set('pos',fmt(p))
    parts[pod].set('attPos0',parts[pod].get('pos'))

    # Configuration and graph checks catch missing parts/modules and dangling links.
    identifiers={p.get('part') for p in parts}
    assert len(identifiers)==len(parts)
    assert sum(x['parent'] is not None for x in info)==len(parts)-1
    for i,p in enumerate(parts):
        cfgmods={m.get('name') for m in info[i]['cfg'].nodes('MODULE')}
        for m in p.nodes('MODULE'):
            assert m.get('name') in cfgmods, (info[i]['key'],m.get('name'))
        for k,v in p.values:
            if k=='link': assert v in identifiers
            if k in ('attN','srfN'): assert v.split(',')[1] in identifiers
        if info[i]['parent'] is not None:
            assert info[i]['parent']<i
    # All engines and separators intentionally form these six launch-to-return stages.
    stage_names={5:'Skipper + 2 Thumper: launch',4:'Separate boosters + ignite 4 Sepratrons',
                 3:'Separate core + ignite transfer Terrier',
                 2:'Separate transfer + ignite lander Terrier',
                 1:'Separate capsule, retaining heat shield',0:'Main parachute'}
    active_stages={int(p.get('istg')) for p in parts if int(p.get('istg'))>=0}
    assert active_stages==set(stage_names)

    densities={'LiquidFuel':.005,'Oxidizer':.005,'SolidFuel':.0075,
               'MonoPropellant':.004,'Ablator':.001,'ElectricCharge':0}
    masses={g:{'wet':0.,'dry':0.,'propellant':0.} for g in ('capsule','lander','transfer','core','booster')}
    for p,x in zip(parts,info):
        mass=float(x['cfg'].get('mass',0))
        resources={r.get('name'):float(r.get('amount',0)) for r in p.nodes('RESOURCE')}
        wet=mass+sum(v*densities.get(k,0) for k,v in resources.items())
        prop=sum(resources.get(k,0)*densities[k] for k in ('LiquidFuel','Oxidizer','SolidFuel'))
        g=masses[x['group']];g['wet']+=wet;g['dry']+=wet-prop;g['propellant']+=prop
    # Include one suited Kerbal as a conservative 94 kg payload allowance.
    masses['capsule']['wet']+=.094; masses['capsule']['dry']+=.094
    cap=masses['capsule']['wet']; land=masses['lander']; trans=masses['transfer']; core=masses['core']; boost=masses['booster']
    landwet=cap+land['wet']; transwet=landwet+trans['wet']; corewet=transwet+core['wet']; wet=corewet+boost['wet']
    dv=lambda isp,w,p:isp*9.80665*math.log(w/(w-p))
    # Integrate the simultaneous burn in vacuum to avoid double-counting core fuel.
    coreflow=650/(320*9.80665); boostflow=600/(210*9.80665)
    # Sepratron propellant is reserved for separation, not ascent thrust.
    ascent_solid = boost['propellant'] - 4*8*.0075
    boosttime=ascent_solid/boostflow
    usedcore=coreflow*boosttime
    boostdv=1250/(coreflow+boostflow)*math.log(wet/(wet-ascent_solid-usedcore))
    coredv=dv(320,corewet-usedcore,core['propellant']-usedcore)
    report={'craft':'Munfalke 1','part_count':len(parts),'crew':1,'mass_t':round(wet,3),
            'booster_revision': 'Original TT-38K geometry, centre radius 2.09 m; 4 angled Sepratrons, stage 4; delayed low-q separation',
            'sea_level_launch_twr':round((650*280/320+600*175/210)/(wet*9.80665),2),
            'lander_mun_twr':round(60/(landwet*1.63),2),
            'ideal_vacuum_delta_v_m_s':{'parallel_booster_burn':round(boostdv),
                'remaining_core':round(coredv),'transfer':round(dv(345,transwet,trans['propellant'])),
                'lander_return':round(dv(345,landwet,land['propellant']))},
            'masses_t':masses,'stages':stage_names,
            'validation':'Part/module availability, unique IDs, attachment graph, stage assignments and propellant mass checked. No in-game flight test.'}
    assert report['sea_level_launch_twr']>1.3
    assert report['ideal_vacuum_delta_v_m_s']['lander_return']>2300
    assert report['lander_mun_twr']>2
    craft=Node('ROOT', [('ship','Munfalke 1'),('version','1.12.5'),
        ('description','Custom Mun lander for 1 Kerbal, flown by the kRPC script munfalke_autoflight.py. MechJeb AR202 case. 4 Sepratrons in stage 4 push the boosters away; drop boosters only at low air load. Stages: 5 launch, 4 boosters, 3 transfer, 2 lander, 1 capsule, 0 parachute. G = landing legs.'),
        ('type','VAB'),('size',fmt((6, max(x['pos'][1] for x in info)+1,4))),
        ('steamPublishedFileId','0'),('persistentId','2609250999'),('rot','0,0,0,1'),
        ('missionFlag','Squad/Flags/default'),('vesselType','Ship')],parts)
    output='\n'.join(craft.render())+'\n'
    assert len(parse(output).nodes('PART'))==len(parts)
    out=ROOT/'munfalke';out.mkdir(exist_ok=True)
    (out/'Munfalke-1.craft').write_text(output,encoding='utf-8')
    (out/'Munfalke-1-checks.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ksp', help='KSP installation directory')
    args = parser.parse_args()
    main(args.ksp)
