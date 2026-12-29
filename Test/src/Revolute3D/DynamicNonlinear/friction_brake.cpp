//std
#include <cmath>

//Test
#include "FEA/Test/inc/Revolute3D.hpp"

//Math
#include "Math/inc/Linear/Matrix.hpp"
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Joints/Type.hpp"
#include "FEA/inc/Mesh/Joints/Revolute3D.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Nodal/Nodal.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

/*
	Rigid arm with a point mass at its end that turns around a hinge with friction. The friction stops it after some turns,
	with a constant deceleration, and then it oscillates around the rest position with the stiffness of the hinge.
*/

//data
static const double T = 6.00e+00;
static const double M = 1.00e+00;
static const double R = 1.00e+00;
static const double d = 1.00e-01;
static const double w = 1.00e+01;
static const double k = 2.00e+02;
static const double my = 2.00e+00;

static double rotation(double t)
{
	//data
	const double I = M * R * R;
	const double p = sqrt(k / I);
	//sticking: up to the friction moment
	const double q1 = my / k;
	const double t1 = asin(q1 * p / w) / p;
	const double w1 = w * cos(p * t1);
	if(t < t1) return w / p * sin(p * t);
	//slipping: up to the rest
	const double t2 = t1 + w1 * I / my;
	const double q2 = q1 + w1 * w1 * I / my / 2;
	if(t < t2) return q2 - my / I * (t2 - t) * (t2 - t) / 2;
	//sticking: oscillation
	return q2 - q1 + q1 * cos(p * (t - t2));
}

void test::revolute3D::dynamic_nonlinear::friction_brake(void)
{
	//data
	fea::Model model;
	math::validation::Validator validator;
	//types
	typedef fea::mesh::nodes::DOF dof;
	typedef fea::mesh::joints::Type joint;
	typedef fea::mesh::elements::Type element;
	const dof dofs[] = {dof::Translation_1, dof::Translation_2, dof::Translation_3};
	//nodes: base and arm
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(0, 0, d);
	model.mesh()->create_node(R, 0, d);
	//joints
	model.mesh()->create_joint(joint::Revolute3D, {0, 1});
	model.mesh()->create_joint(joint::Rigid3D, {1, 2});
	((fea::mesh::joints::Revolute3D*) model.mesh()->joint(0))->friction_moment(my);
	((fea::mesh::joints::Revolute3D*) model.mesh()->joint(0))->friction_stiffness(k);
	//elements
	for(uint32_t i = 0; i < 3; i++)
	{
		model.mesh()->create_element(element::Nodal, {2});
		((fea::mesh::elements::Nodal*) model.mesh()->element(i))->inertia(M);
		((fea::mesh::elements::Nodal*) model.mesh()->element(i))->dof(dofs[i]);
	}
	//supports
	model.boundary()->create_support(0, dof::Rotation_1);
	model.boundary()->create_support(0, dof::Rotation_2);
	model.boundary()->create_support(0, dof::Rotation_3);
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	//initials
	model.boundary()->create_initial(1, dof::Rotation_3, 0, w);
	model.boundary()->create_initial(2, dof::Translation_2, 0, w * R);
	//setup: there are no loads
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(6000);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(2);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Revolute 3D/Dynamic Nonlinear/Friction Brake");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Revolute 3D/Dynamic Nonlinear/Friction Brake/data.txt", {
		{2, dof::Translation_1}, {2, dof::Translation_2}
	});
	//validator
	for(uint32_t i = 0; i < 2; i++)
	{
		validator.create_item();
		validator.item(i)->load_numeric("Test/data/Revolute 3D/Dynamic Nonlinear/Friction Brake/data.txt", 6, 3 * i);
	}
	validator.item(1)->function([](double t){ return R * sin(rotation(t)); });
	validator.item(0)->function([](double t){ return R * (cos(rotation(t)) - 1); });
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Revolute 3D/Dynamic Nonlinear/Friction Brake/plot.gp");
}