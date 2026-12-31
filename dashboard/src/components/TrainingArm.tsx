import { modernArm, type Target } from '../lib/trainingArm'

type Props = {
  target: Target
  waiting: boolean
  onChange: (target: Target) => void
}

export function TrainingTarget({ target, waiting, onChange }: Props) {
  return (
    <section className="training-target" data-target={target}>
      <label>Control target
        <select aria-label="Control target" value={target}
          onChange={e => onChange(e.currentTarget.value as Target)}>
          <option value="drive">Drive</option>
          <option value="joint">Arm · Joints</option>
          <option value="tool">Arm · Cartesian</option>
        </select>
      </label>
      <small role="status">
        {waiting ? 'Center sticks and release buttons and triggers.' : 'D-pad ↑ · Next mode'}
      </small>
      {target !== 'drive' && (
        <div className="arm-keymap">
          <span>Left stick</span><b>{target === 'joint' ? 'J1 / J2' : 'Y / X'}</b>
          <span>Right stick</span><b>{target === 'joint' ? 'J4 / J3' : 'Roll / Pitch'}</b>
          <span>LT / RT</span><b>{target === 'joint' ? 'J5' : 'Z'}</b>
          {!modernArm && <><span>D-pad ← →</span><b>{target === 'joint' ? 'J6' : 'Yaw'}</b></>}
          <span>{modernArm ? 'L1 / R1' : 'LB / RB'}</span><b>Close / Open</b>
        </div>
      )}
    </section>
  )
}
