//std
#include <cmath>

//Test
#include "FEA/Test/inc/Beam3D.hpp"

//Sections
#include "Sections/inc/Generic.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/Node.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;

/*
	L shaped cantilever with an out of plane force at the elbow, which grows to 50 at t = 1 and vanishes at t = 2. It
	then vibrates freely in bending and torsion, with amplitudes as large as its legs.
	Data and published curves: Simo and Vu-Quoc, "On the dynamics of finite-strain rods undergoing large motions - the
	three-dimensional case", report UCB/ERL M86/11, 1986.
	The rotational inertia of the paper is not the one of a section with these stiffnesses. The difference is given by a
	second layer of elements with rotational inertia and almost no stiffness or mass.
	The published curves, with 10 quadratic elements, were digitized from the scanned figure 5.2.2, with an error of
	about 1% of the range. The paper uses a time step of 0.25, which also affects its results. A smaller one is needed
	here to converge.
*/

//data
static const uint32_t ne = 10;
static const uint32_t ns = 600;
static const double F = 5.00e+01;
static const double T = 3.00e+01;
static const double L = 1.00e+01;
static const double J = 1.00e+01;
static const double EA = 1.00e+06;
static const double EI = 1.00e+03;

void test::beam3D::dynamic_nonlinear::right_angle_cantilever(void)
{
	//data
	fea::Model model;
	sections::Generic beam, layer;
	math::validation::Validator validator;
	materials::Uniaxial beam_material, layer_material;
	//nodes
	for(uint32_t i = 0; i <= 2 * ne; i++)
	{
		model.mesh()->create_node(fmin(i * L / ne, L), fmax(i * L / ne - L, 0), 0);
	}
	//sections
	beam.area(1);
	beam.shear_area(0, 2);
	beam.shear_area(1, 2);
	beam.inertia(0, EI / EA);
	beam.inertia(1, EI / EA);
	beam.torsion_constant(EI / EA * 2);
	layer.inertia(0, 1);
	layer.inertia(1, 1);
	layer.area(1.00e-09);
	layer.shear_area(0, 1.00e-09);
	layer.shear_area(1, 1.00e-09);
	beam_material.specific_mass(1);
	beam_material.elastic_modulus(EA);
	layer_material.elastic_modulus(1.00e-06);
	layer_material.specific_mass(J - EI / EA);
	//elements
	for(uint32_t i = 0; i < 2 * 2 * ne; i++)
	{
		const uint32_t j = i % (2 * ne);
		model.mesh()->create_element(fea::mesh::elements::Type::Beam3D, {j, j + 1});
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->section(i < 2 * ne ? &beam : &layer);
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->material(i < 2 * ne ? &beam_material : &layer_material);
	}
	fea::mesh::elements::Beam::shear(true);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	model.boundary()->create_support(0, dof::Rotation_1);
	model.boundary()->create_support(0, dof::Rotation_2);
	model.boundary()->create_support(0, dof::Rotation_3);
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(ne, dof::Translation_3, F);
	model.boundary()->load_case(0)->load_node(0)->time_function([](double t){ return fmax(1 - fabs(t - 1), 0); });
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(2 * ne);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_3);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-05);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	fea::mesh::elements::Beam::shear(false);
	//save
	model.save_results("Test/data/Beam 3D/Dynamic Nonlinear/Right Angle Cantilever");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Beam 3D/Dynamic Nonlinear/Right Angle Cantilever/data.txt", {
		{ne, dof::Translation_3}, {2 * ne, dof::Translation_3}
	});
	//validator: elbow and tip
	validator.create_item();
	validator.create_item();
	validator.item(0)->tolerance(2.00e-02);
	validator.item(1)->tolerance(2.00e-02);
	validator.item(0)->load_numeric("Test/data/Beam 3D/Dynamic Nonlinear/Right Angle Cantilever/data.txt", 6, 0);
	validator.item(1)->load_numeric("Test/data/Beam 3D/Dynamic Nonlinear/Right Angle Cantilever/data.txt", 6, 3);
	validator.item(0)->load_reference("Test/data/Beam 3D/Dynamic Nonlinear/Right Angle Cantilever/published-elbow.dat", 0, 1);
	validator.item(1)->load_reference("Test/data/Beam 3D/Dynamic Nonlinear/Right Angle Cantilever/published-tip.dat", 0, 1);
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Beam 3D/Dynamic Nonlinear/Right Angle Cantilever/plot.gp");
}