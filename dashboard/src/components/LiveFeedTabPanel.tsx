import { trainingArm } from '../lib/trainingArm'
import TrainingArmView from './TrainingArmView'
import ConfiguredVideoGrid from './ConfiguredVideoGrid'

if (import.meta.env.MODE === 'training') {
  void import('./TrainingCameras.css')
}

const LiveFeedTabPanel = () => {
  const training = import.meta.env.MODE === 'training'
  return (
    <div className={training ? 'live-feed-panel training-cameras' : 'live-feed-panel'} role="tabpanel">
      <ConfiguredVideoGrid title="Live Feed" large showReconnect showStreamControls={!training} />
      {import.meta.env.MODE === 'training' && trainingArm && <TrainingArmView />}
    </div>
  )
}

export default LiveFeedTabPanel
