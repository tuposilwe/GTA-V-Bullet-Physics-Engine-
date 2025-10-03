#include <btBulletDynamicsCommon.h>
#include <iostream>

int main() {
    // ------------------------------
    // 1. Bullet Physics Initialization
    // ------------------------------
    btDefaultCollisionConfiguration* collisionConfiguration = new btDefaultCollisionConfiguration();
    btCollisionDispatcher* dispatcher = new btCollisionDispatcher(collisionConfiguration);
    btBroadphaseInterface* overlappingPairCache = new btDbvtBroadphase();
    btSequentialImpulseConstraintSolver* solver = new btSequentialImpulseConstraintSolver;
    btDiscreteDynamicsWorld* dynamicsWorld = new btDiscreteDynamicsWorld(dispatcher, overlappingPairCache, solver, collisionConfiguration);

    dynamicsWorld->setGravity(btVector3(0, -9.81f, 0));

    // ------------------------------
    // 2. Create Ground Plane
    // ------------------------------
    btCollisionShape* groundShape = new btStaticPlaneShape(btVector3(0, 1, 0), 0); // normal, plane height
    btDefaultMotionState* groundMotionState = new btDefaultMotionState(btTransform::getIdentity());
    btRigidBody::btRigidBodyConstructionInfo groundRB(0, groundMotionState, groundShape);
    btRigidBody* groundBody = new btRigidBody(groundRB);
    dynamicsWorld->addRigidBody(groundBody);

    // ------------------------------
    // 3. Create Falling Box
    // ------------------------------
    btCollisionShape* boxShape = new btBoxShape(btVector3(0.5, 0.5, 0.5)); // half extents

    btScalar mass = 1.0f;
    btVector3 inertia(0, 0, 0);
    boxShape->calculateLocalInertia(mass, inertia);

    btTransform startTransform;
    startTransform.setIdentity();
    startTransform.setOrigin(btVector3(0, 10, 0)); // start 10 units above ground

    btDefaultMotionState* boxMotionState = new btDefaultMotionState(startTransform);
    btRigidBody::btRigidBodyConstructionInfo boxRBInfo(mass, boxMotionState, boxShape, inertia);
    btRigidBody* boxBody = new btRigidBody(boxRBInfo);

    dynamicsWorld->addRigidBody(boxBody);

    // ------------------------------
    // 4. Simulation Loop
    // ------------------------------
    btScalar timeStep = 1.0f / 60.0f; // 60 FPS
    int numSteps = 300; // simulate 5 seconds

    for (int i = 0; i < numSteps; i++) {
        dynamicsWorld->stepSimulation(timeStep);

        btTransform trans;
        boxBody->getMotionState()->getWorldTransform(trans);

        std::cout << "Step " << i << ": Box height = " << trans.getOrigin().getY() << std::endl;
    }

    // ------------------------------
    // 5. Cleanup
    // ------------------------------
    dynamicsWorld->removeRigidBody(boxBody);
    dynamicsWorld->removeRigidBody(groundBody);
    delete boxBody->getMotionState();
    delete boxBody;
    delete boxShape;
    delete groundBody->getMotionState();
    delete groundBody;
    delete groundShape;
    delete dynamicsWorld;
    delete solver;
    delete overlappingPairCache;
    delete dispatcher;
    delete collisionConfiguration;

    return 0;
}
