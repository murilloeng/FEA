//std
#include <cmath>

//Test
#include "FEA/Test/inc/Beam2D.hpp"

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
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam2D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/Node.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;

/*
	The "flying spaghetti": the beam of the free flight example with a bending stiffness five times smaller, so that it
	coils and uncoils during the flight.
	Data and published shapes: Simo and Vu-Quoc, "A novel approach to the dynamics of flexible beams under large overall
	motions - the plane case", report UCB/ERL M85/63, 1985.
	The rotational inertia of the paper, 10 per unit length, is not the one of a section with these stiffnesses. The
	difference is given by a second layer of elements with rotational inertia and almost no stiffness or mass.
	The time step of the paper, 0.1, is used. The loads vary linearly inside the first step and inside the one after the
	removal, which is what the trapezoidal rule of the paper sees.
	The published values were digitized from the scanned figures, with an error of about 1% of the length.
	Some ends of the published curves are hidden by other curves, and are not included in the comparison. The times that
	are not written in the figures were assigned from the order of the curves.
*/

//data
static const uint32_t ne = 10;
static const uint32_t ns = 80;
static const uint32_t nk = 5;
static const double T = 8.00e+00;
static const double M = 8.00e+01;
static const double F = 8.00e+00;
static const double Tl = 2.50e+00;
static const double Th = 1.00e-01;
static const double E = 1.00e+04;
static const double EI = 1.00e+02;

static double load(double t)
{
	return fmin(t / Th, fmax(fmin(1 - (t - Tl) / Th, 1), 0));
}

void test::beam2D::dynamic_nonlinear::flying_spaghetti(void)
{
	//data
	fea::Model model;
	sections::Generic beam, layer;
	math::validation::Validator validator;
	materials::Uniaxial beam_material, layer_material;
	//nodes
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.mesh()->create_node(6 - 6.00 * i / ne, 8.00 * i / ne, 0);
	}
	//sections
	beam.area(1);
	beam.shear_area(0, 2);
	beam.inertia(1, EI / E);
	layer.area(1.00e-09);
	layer.inertia(1, 1);
	layer.shear_area(0, 1.00e-09);
	beam_material.specific_mass(1);
	beam_material.elastic_modulus(E);
	layer_material.elastic_modulus(1.00e-06);
	layer_material.specific_mass(10 - EI / E);
	//elements
	for(uint32_t i = 0; i < 2 * ne; i++)
	{
		const uint32_t j = i % ne;
		model.mesh()->create_element(fea::mesh::elements::Type::Beam2D, {j, j + 1});
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->section(i < ne ? &beam : &layer);
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->material(i < ne ? &beam_material : &layer_material);
	}
	fea::mesh::elements::Beam::shear(true);
	//loads
	model.boundary()->create_load_case();
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->load_case(0)->create_load_node(0, dof::Rotation_3, -M);
	model.boundary()->load_case(0)->create_load_node(0, dof::Translation_1, F);
	model.boundary()->load_case(0)->load_node(0)->time_function(load);
	model.boundary()->load_case(0)->load_node(1)->time_function(load);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-06);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	fea::mesh::elements::Beam::shear(false);
	//save
	FILE* file = fopen("Test/data/Beam 2D/Dynamic Nonlinear/Flying Spaghetti/shapes.txt", "w");
	for(uint32_t i = 0; i < model.analysis()->solver_dynamic_nonlinear()->step(); i += nk)
	{
		for(uint32_t j = 0; j <= ne; j++)
		{
			const fea::mesh::nodes::Node* node = model.mesh()->node(j);
			const double x1 = node->position()[0] + node->state(dof::Translation_1, i);
			const double x2 = node->position()[1] + node->state(dof::Translation_2, i);
			fprintf(file, "%+.6e %+.6e %+.6e\n", i * T / ns, x1, x2);
		}
		fprintf(file, "\n");
	}
	fclose(file);
	model.save_results("Test/data/Beam 2D/Dynamic Nonlinear/Flying Spaghetti");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Beam 2D/Dynamic Nonlinear/Flying Spaghetti/data.txt", {
		{0, dof::Translation_1}, {0, dof::Translation_2}, {ne, dof::Translation_1}, {ne, dof::Translation_2}
	});
	//validator: lower and upper ends
	for(uint32_t i = 0; i < 4; i++)
	{
		validator.create_item();
		if(i == 0) validator.item(i)->adjuster_numeric([](double&, double& u){ u += 6; });
		if(i == 3) validator.item(i)->adjuster_numeric([](double&, double& u){ u += 8; });
		validator.item(i)->load_numeric("Test/data/Beam 2D/Dynamic Nonlinear/Flying Spaghetti/data.txt", 12, 3 * i);
		validator.item(i)->load_reference(i < 2 ? "Test/data/Beam 2D/Dynamic Nonlinear/Flying Spaghetti/published-lower.dat" : "Test/data/Beam 2D/Dynamic Nonlinear/Flying Spaghetti/published-upper.dat", 0, i % 2 + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Beam 2D/Dynamic Nonlinear/Flying Spaghetti/plot.gp");
}