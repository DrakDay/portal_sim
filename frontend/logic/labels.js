// The Chinese name of every identifier the gateway sends: instrument kinds, defects, parts, places, robot steps. An
// identifier with no name here is shown as it is.
'use strict';

const Labels = (() => {
  const KIND_LABEL = { lidar: 'LiDAR', rgb: '相机', thermal: '热像', acoustic: '声源' };
  const DEFECT_LABEL = { bearing_overheat: '轴承过热', wheel_overheat: '车轮过热', abnormal_sound: '异响' };
  const COMPONENT_LABEL = { bearing: '轴承', wheel: '车轮', axle: '车轴', body: '车体' };
  const PTZ_LABEL = { rgb: '云台相机', thermal: '云台热像' };
  const UNIT_LABEL = { C: '°C' };
  // Health of one instrument (portal_core/live/metrics.py): [state class, name].
  const DEVICE_STATE = {
    ok: ['ok', '正常'], completed: ['ok', '已完成'], paused: ['idle', '已暂停'], idle: ['idle', '空闲'],
    stale: ['warn', '过期'], 'no data': ['bad', '无数据'], 'not captured': ['off', '未采集'],
  };
  const END_REASON = [
    [/^the decision seat concluded$/, '决策者结束了巡检'],
    [/^the decision seat did not answer in time$/, '决策者没有按时回答'],
    [/^decision rounds exhausted/, '用完了决策次数'],
    [/^the simulator disconnected/, '仿真断开了'],
    [/^the gateway switched its source/, '打开了别的录制'],
    [/^the pass ended before the inspection did/, '过车先结束了'],
  ];
  // The limits every report states (orchestration/inspection.py), by how they begin.
  const LIMITS = [
    [/^defect_confidence is the alert score/, '分数是超过阈值的程度，不是概率。'],
    [/^measurement and association confidence/, '测量和关联的可信度没有计算，严重程度未知。'],
    [/^re-inspection images are not processed/, '机器狗的照片没有经过分析，不改变任何异常。'],
  ];

  const sideLabel = s => (s === 'left' ? '左侧' : s === 'right' ? '右侧' : s || '');
  function locationLabel(location) {
    const m = /^axle_(\d+)_(left|right)$/.exec(location || '');
    return m ? `第 ${m[1]} 轴${sideLabel(m[2])}` : (location || '—');
  }
  function partLabel(part) {
    const m = /^([a-z]+)_(\d+)_(left|right)$/.exec(part || '');
    return m ? `第 ${m[2]} 轴${sideLabel(m[3])}${COMPONENT_LABEL[m[1]] || m[1]}` : (part || '没有对应部件');
  }
  // An instrument by where it is mounted and what it is: 左侧热像, 顶部相机.
  function instrumentLabel(inst) {
    if (!inst) return '';
    const place = inst.side ? sideLabel(inst.side) : inst.mount === 'beam_underside' ? '顶部' : '';
    const kind = KIND_LABEL[inst.type] || inst.type;
    return `${place}${/^[A-Z]/.test(kind) && place ? ' ' : ''}${kind}`;
  }
  const unitLabel = u => UNIT_LABEL[u] || u || '';
  const firstMatch = (table, text) => { for (const [re, zh] of table) if (re.test(text || '')) return zh; return text || ''; };

  return {
    KIND_LABEL, DEFECT_LABEL, COMPONENT_LABEL, PTZ_LABEL, DEVICE_STATE,
    sideLabel, locationLabel, partLabel, instrumentLabel, unitLabel,
    endReasonLabel: r => firstMatch(END_REASON, r), limitLabel: t => firstMatch(LIMITS, t),
  };
})();

if (typeof module !== 'undefined') module.exports = Labels;
