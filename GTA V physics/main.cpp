#include <btBulletDynamicsCommon.h>
#include <iostream>

int main() {
    // Broadphase
    btBroadphaseInterface* broadphase = new btDbvtBroadphase();

    // Collision Configuration and Dispatcher
    btDefaultCollisionConfiguration* collisionConfiguration = new btDefaultCollisionConfiguration();
    btCollisionDispatcher* dispatcher = new btCollisionDispatcher(collisionConfiguration);

    // Solver
    btSequentialImpulseConstraintSolver* solver = new btSequentialImpulseConstraintSolver;

    // Dynamics World
    btDiscreteDynamicsWorld* dynamicsWorld =
        new btDiscreteDynamicsWorld(dispatcher, broadphase, solver, collisionConfiguration);

    dynamicsWorld->setGravity(btVector3(0, -10, 0));

    std::cout << "Bullet Physics initialized successfully!" << std::endl;

    // Cleanup
    delete dynamicsWorld;
    delete solver;
    delete dispatcher;
    delete collisionConfiguration;
    delete broadphase;

    return 0;
}
