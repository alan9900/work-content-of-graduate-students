function objectives = research_objectives(designs)
% Convert physical objectives to the common minimization convention.
% Mass and cycle electricity are minimized. The electromagnetic score is maximized.
objectives = [designs.systemMass_kg, designs.terminal_kWh, -designs.emScore];
end
