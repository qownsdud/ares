import { createRoot } from 'react-dom/client'
import App from './App'
import './styles.css'
import './dashboard.css'

// StrictMode 는 개발 모드에서 effect 를 두 번 실행해 rosbridge 연결/로그가 중복되므로 쓰지 않는다.
createRoot(document.getElementById('root')!).render(<App />)
