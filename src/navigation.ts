import { router } from 'expo-router'

// Where the app goes. Robot screens sit on top of the fleet screen in the root stack.

export type RobotTab = 'drive' | 'actions' | 'modes' | 'sensors'

export const robotHref = (id: string, tab: RobotTab = 'drive') => ({ pathname: `/robot/[id]/${tab}` as const, params: { id } })

// open a robot's screens from the fleet; a second tap while it opens changes nothing
export const openRobot = (id: string) => router.navigate(robotHref(id))

// swap the open robot for another, keeping the fleet underneath
export const switchRobot = (id: string) => router.replace(robotHref(id))

// back to the fleet screen already underneath, rather than a new one on top
export const backToFleet = () => router.dismissTo('/')
