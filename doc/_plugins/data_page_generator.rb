# coding: utf-8
# Generate pages from individual records in yml files
# (c) 2014-2016 Adolfo Villafiorita
# Distributed under the conditions of the MIT License

require 'json'
require_relative 'doxygen.rb'

module Jekyll

  module Sanitizer
    # strip characters and whitespace to create valid filenames, also lowercase
    def sanitize_filename(name)
      if(name.is_a? Integer)
        return name.to_s
      end
      return name.tr(
  "ÀÁÂÃÄÅàáâãäåĀāĂăĄąÇçĆćĈĉĊċČčÐðĎďĐđÈÉÊËèéêëĒēĔĕĖėĘęĚěĜĝĞğĠġĢģĤĥĦħÌÍÎÏìíîïĨĩĪīĬĭĮįİıĴĵĶķĸĹĺĻļĽľĿŀŁłÑñŃńŅņŇňŉŊŋÑñÒÓÔÕÖØòóôõöøŌōŎŏŐőŔŕŖŗŘřŚśŜŝŞşŠšſŢţŤťŦŧÙÚÛÜùúûüŨũŪūŬŭŮůŰűŲųŴŵÝýÿŶŷŸŹźŻżŽž",
  "AAAAAAaaaaaaAaAaAaCcCcCcCcCcDdDdDdEEEEeeeeEeEeEeEeEeGgGgGgGgHhHhIIIIiiiiIiIiIiIiIiJjKkkLlLlLlLlLlNnNnNnNnnNnNnOOOOOOooooooOoOoOoRrRrRrSsSsSsSssTtTtTtUUUUuuuuUuUuUuUuUuUuWwYyyYyYZzZzZz"
).downcase.strip.gsub(' ', '-').gsub(/[^\w.-]/, '')
    end
  end

  class AllSchemasPage < Page
    include Sanitizer

    def display_category(category)
      return @categories.include?(category)
    end

    def schema_description(schema)
      return schema["description"] if schema["description"]
      Array(schema["allOf"]).each do |part|
        description = schema_description(part) if part.is_a?(Hash)
        return description if description
      end
      nil
    end

    def initialize(site, base, out, schemas, categories, links = {})
      @site = site
      @base = base
      @dir = '/'
      @name = out
      @categories = categories

      menu = {}
      categories.each do |category|
        menu[category] = {}
        schemas[category].each do |name, schema|
          # one can include the full namespace API
          # in the title to automatically link it with the corresponding doxygen page
          # Strip the namespace for the menu display
          display = (schema["title"] || name).split("::").last
          menu[category][name] = {
            "active" => false,
            "display" => display
          }
        end
      end

      self.process(@name)
      self.read_yaml(File.join(base, '_layouts'), "json.html")
      self.data['title'] = 'titles.json'
      self.data['menu'] = menu
      self.data['schema_manifest'] = {}
      self.data['links'] = links
      schemas.each { |category, cat_schemas|
        if display_category(category) || category == "common"
          self.data['schema_manifest'][category] = {}
          cat_schemas.each { |name, schema|
            self.data['schema_manifest'][category][name] = {
              "title" => schema["title"] || name,
              "display" => schema["title"] ? schema["title"].split("::").last : name,
              "description" => schema_description(schema),
              "schema_type" => schema["type"],
              "has_alternatives" => !!(schema["oneOf"] || schema["anyOf"]),
              "schema_url" => "json/schemas/#{category}/#{name}.json",
              "source_url" => schema["source_url"],
              "documentation_href" => schema["documentation_href"],
              "api" => schema["api"]
            }
            if schema["type"] == "array" && schema["items"].is_a?(Hash) && schema["items"]["$ref"]
              self.data['schema_manifest'][category][name]["items_ref"] = schema["items"]["$ref"]
            end

            if display_category(category)
              example_json = {}
              example_json["lang"] = "json"
              example_json["name"] = "JSON"
              json_path = File.join(base, '_examples', 'json', category, name + '.json')
              begin
                example_json["source"] = File.read(json_path)
              rescue Errno::ENOENT
                msg = "ERROR: JSON example file not found. Please create: #{json_path}"
                example_json["source"] = "//#{msg}"
                puts msg
              end

              example_yaml = {}
              example_yaml["lang"] = "yaml"
              example_yaml["name"] = "YAML"
              yaml_path = File.join(base, '_examples', 'yaml', category, name + '.yaml')
              begin
                example_yaml["source"] = File.read(yaml_path)
              rescue Errno::ENOENT
                msg = "ERROR: YAML example file not found. Please create: #{yaml_path}"
                example_yaml["source"] = "# #{msg}"
                puts msg
              end

              self.data['schema_manifest'][category][name]["example"] = [example_json, example_yaml]
            end
          }
        end
      }
    end
  end


  class SchemaPagesGenerator < Generator
    safe true

    # Try to resolve Doxygen link based on the schema's title and the doxytag file
    # Fills schema.api:
    # - doxygen id if there a doxygen entry was found in the doxytag file
    # - empty otherwise
    def resolveDoxygen(schema, name)
      return if name.nil? || name.empty?
      doxygenId = get_page(name)
      unless doxygenId.empty?
        schema["api"] = doxygenId
      end
    end

    def generate(site)
      return if ENV['MC_RTC_JEKYLL_SKIP_JSON_SCHEMAS'] == '1'

      site.data["schemas"].each { |category, schemas|
        schemas.each { |name, schema|
          schema["source_file"] = "doc/_data/schemas/#{category}/#{name}.json"
          schema["source_url"] = "json/schemas/#{category}/#{name}.json"
          schema["documentation_href"] = if %w[mc_rtc mc_control mc_rbdyn ConstraintSet MetaTask State Observers].include?(category)
                                          "json.html##{category}/#{name}"
                                        else
                                          "json-full.html##{category}/#{name}"
                                        end
          resolveDoxygen(schema, schema["title"]) if category != "common"
        }
      }

      default_categories = ["mc_rtc", "mc_control", "mc_rbdyn", "ConstraintSet", "MetaTask", "State", "Observers"]
      site.pages << AllSchemasPage.new(site, site.source, 'json.html', site.data["schemas"], default_categories, {"All objects" => 'json-full.html'})
      site.pages << AllSchemasPage.new(site, site.source, 'json-full.html', site.data["schemas"], ["Eigen", "SpaceVecAlg", "RBDyn", "Tasks", "GUI"] + default_categories)
    end
  end

end
