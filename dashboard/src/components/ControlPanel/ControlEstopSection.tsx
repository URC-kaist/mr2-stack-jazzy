import { useXbeeGateway } from '../../hooks/useXbeeGateway'
import './ControlEstopSection.css'

const ControlEstopSection = ({ onStop }: { onStop: () => void }) => {
  const { gateway } = useXbeeGateway()

  const handleEstop = () => {
    onStop()
    gateway.sendMissionControl({
      command: 3,
      clear_costmap: true,
      mission_id: 0,
    })
  }

  return (
    <section className="panel-section estop-section">
      <button className="btn danger estop" type="button" onClick={handleEstop}>
        E-Stop
      </button>
    </section>
  )
}

export default ControlEstopSection
